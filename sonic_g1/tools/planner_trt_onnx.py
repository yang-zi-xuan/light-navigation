"""Rewrite planner_sonic.onnx into a TensorRT 8.5 (JetPack 5) compatible graph and check it on CPU.

The three graph rewrites are ported from OnboardMimic (LambdaHumanoid/OnboardMimic, Apache-2.0,
onboardmimic/backends/sonic/deploy/onboard/{convert_layernorm,fold_topk_shape,convert_einsum}.py), which
validated them on a JetPack 5 G1:
  1. LayerNormalization -> FP32 ReduceMean/Sub/Mul/Sqrt/Div primitives (TRT 8.5 parser has no LayerNorm);
  2. TopK K computed from Shape/Gather -> constant (provably static shapes only);
  3. Einsum '...xnm,...xno->...xmo' -> Transpose + MatMul.
The original model is never modified. Exit status is non-zero unless the rewritten model matches the original
on CPU ONNX Runtime (atol = rtol = 5e-4) for idle / slow-walk / squat cases.

    python tools/planner_trt_onnx.py planner_sonic.onnx planner_sonic_trt.onnx
"""
import argparse
import json
import sys
import time

import numpy as np
import onnx
import onnxruntime as ort
from onnx import TensorProto
from onnx import helper as h
from onnx import numpy_helper as nh


def expand_layernorm(m):
    assert next(x.version for x in m.opset_import if x.domain == '') == 17, 'expects opset 17'
    nodes, count = [], 0
    for n in m.graph.node:
        if n.op_type != 'LayerNormalization':
            nodes.append(n)
            continue
        attrs = {a.name: h.get_attribute_value(a) for a in n.attribute}
        if attrs.get('axis', -1) != -1 or attrs.get('stash_type', 1) != 1 or any(n.output[1:]):
            raise RuntimeError('Unsupported LayerNorm contract: ' + n.name)
        prefix = n.name + '/onboard_decomposed'
        x, w, b = n.input
        eps = prefix + '/eps'
        m.graph.initializer.append(h.make_tensor(eps, TensorProto.FLOAT, [], [attrs.get('epsilon', 1e-5)]))

        def add(op, ins, label, **kw):
            out = prefix + '/' + label
            nodes.append(h.make_node(op, ins, [out], name=out, **kw))
            return out
        mean = add('ReduceMean', [x], 'mean', axes=[-1], keepdims=1)
        centered = add('Sub', [x, mean], 'centered')
        var = add('ReduceMean', [add('Mul', [centered, centered], 'square')], 'variance', axes=[-1], keepdims=1)
        std = add('Sqrt', [add('Add', [var, eps], 'variance_eps')], 'std')
        scaled = add('Mul', [add('Div', [centered, std], 'normalized'), w], 'scaled')
        nodes.append(h.make_node('Add', [scaled, b], list(n.output[:1]), name=prefix + '/result'))
        count += 1
    m.graph.ClearField('node')
    m.graph.node.extend(nodes)
    for n in m.graph.node:
        n.doc_string = ''
    return count


def fold_topk(m):
    inferred = onnx.shape_inference.infer_shapes(m, data_prop=True)
    shapes = {v.name: [d.dim_value if d.HasField('dim_value') else None for d in v.type.tensor_type.shape.dim]
              for v in list(inferred.graph.value_info) + list(inferred.graph.input) + list(inferred.graph.output)}
    producers = {o: n for n in m.graph.node for o in n.output}
    initializers = {v.name: nh.to_array(v) for v in m.graph.initializer}

    def constant(name):
        if name in initializers:
            return initializers[name]
        n = producers[name]
        if n.op_type == 'Constant':
            return nh.to_array(next(a.t for a in n.attribute if a.name == 'value'))
        from onnx.reference import ReferenceEvaluator
        consts = [nh.from_array(constant(i), i) for i in n.input]
        graph = h.make_graph([n], 'constant', [], [h.make_tensor_value_info(name, TensorProto.INT64, None)], consts)
        model = h.make_model(graph, opset_imports=[h.make_opsetid('', 17)])
        return ReferenceEvaluator(model).run(None, {})[list(n.output).index(name)]

    def static_shape(name):
        dims = shapes.get(name)
        if dims is not None and all(v is not None for v in dims):
            return dims
        n = producers[name]
        if n.op_type == 'Expand':
            return list(np.broadcast_shapes(static_shape(n.input[0]), constant(n.input[1]).tolist()))
        if n.op_type == 'Tile':
            return (np.asarray(static_shape(n.input[0])) * constant(n.input[1])).tolist()
        if n.op_type == 'Cast':
            return static_shape(n.input[0])
        if n.op_type in ('Less', 'Where'):
            return list(np.broadcast_shapes(*(static_shape(i) for i in n.input)))
        if n.op_type == 'Constant':
            return list(constant(name).shape)
        if n.op_type == 'Reshape':
            source, target = static_shape(n.input[0]), constant(n.input[1]).tolist()
            target = [source[i] if v == 0 else v for i, v in enumerate(target)]
            assert target.count(-1) <= 1
            if -1 in target:
                target[target.index(-1)] = int(np.prod(source) // (-np.prod(target)))
            assert int(np.prod(source)) == int(np.prod(target))
            return target
        raise RuntimeError('Cannot prove static shape: ' + name)

    report = []
    for n in m.graph.node:
        if n.op_type != 'TopK':
            continue
        gather = producers[n.input[1]]
        assert gather.op_type == 'Gather'
        shape = producers[gather.input[0]]
        assert shape.op_type == 'Shape'
        dims = static_shape(shape.input[0])
        k = np.asarray(dims, dtype=np.int64)[constant(gather.input[1])]
        name = n.name + '/onboard_static_k'
        m.graph.initializer.append(nh.from_array(k, name))
        n.input[1] = name
        report.append({'node': n.name, 'k': k.tolist()})
    return report


def lower_einsum(m):
    inferred = onnx.shape_inference.infer_shapes(m)
    ranks = {v.name: len(v.type.tensor_type.shape.dim) for v in list(inferred.graph.value_info) + list(inferred.graph.input)}
    nodes, count = [], 0
    for n in m.graph.node:
        if n.op_type != 'Einsum':
            nodes.append(n)
            continue
        equation = next(a.s.decode() for a in n.attribute if a.name == 'equation').replace(' ', '')
        assert equation == '...xnm,...xno->...xmo', equation
        rank = ranks[n.input[0]]
        assert rank >= 3
        perm = list(range(rank))
        perm[-2:] = perm[-2:][::-1]
        temp = n.name + '/onboard_transposed'
        nodes += [h.make_node('Transpose', [n.input[0]], [temp], perm=perm, name=temp),
                  h.make_node('MatMul', [temp, n.input[1]], list(n.output), name=n.name + '/onboard_matmul')]
        count += 1
    m.graph.ClearField('node')
    m.graph.node.extend(nodes)
    return count


def feeds(session):
    stand = np.zeros(29, np.float32)
    for side in (0, 6):  # motor order: hip pitch, knee, ankle pitch
        stand[side], stand[side + 3], stand[side + 4] = -0.312, 0.669, -0.363
    stand[[15, 22]], stand[[16, 23]], stand[[18, 25]] = 0.2, (0.2, -0.2), 0.6
    cases = []
    for mode in (0, 1, 4):
        feed = {}
        for v in session.get_inputs():
            dtype = {'tensor(float)': np.float32, 'tensor(int64)': np.int64, 'tensor(int32)': np.int32}[v.type]
            a = np.zeros([x if isinstance(x, int) else 1 for x in v.shape], dtype=dtype)
            if v.name == 'context_mujoco_qpos':
                q = a.reshape(-1, 36)
                q[:, 2], q[:, 3], q[:, 7:] = 0.78874, 1, stand
            elif v.name == 'mode':
                a.fill(mode)
            elif v.name in ('facing_direction', 'movement_direction'):
                a.flat[0] = 1
            elif v.name == 'target_vel':
                a.fill(0.4 if mode == 1 else -1)
            elif v.name == 'height':
                a.fill(0.75 if mode == 4 else -1)
            elif v.name == 'random_seed':
                a.fill(1234)
            elif v.name == 'allowed_pred_num_tokens':
                a.flat[:6] = 1
            feed[v.name] = a
        cases.append(feed)
    return cases


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('source')
    parser.add_argument('output')
    args = parser.parse_args()
    m = onnx.load(args.source)
    report = {'layernorm_expanded': expand_layernorm(m)}
    report['topk_folded'] = fold_topk(m)
    report['einsum_lowered'] = lower_einsum(m)
    onnx.checker.check_model(m)
    onnx.save(m, args.output)
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    sessions = [ort.InferenceSession(p, sess_options=options, providers=['CPUExecutionProvider'])
                for p in (args.source, args.output)]
    report['cases'] = []
    for feed in feeds(sessions[0]):
        outputs = []
        for s in sessions:
            start = time.monotonic()
            outputs.append(s.run(None, feed))
            elapsed = time.monotonic() - start
        errors = [float(np.max(np.abs(a.astype(np.float64) - b))) for a, b in zip(*outputs)]
        ok = all(np.allclose(a, b, atol=5e-4, rtol=5e-4) for a, b in zip(*outputs))
        report['cases'].append({'mode': int(feed['mode'].flat[0]), 'max_abs_errors': errors, 'match': ok,
                                'rewritten_cpu_ms': elapsed * 1000})
    report['passed'] = all(c['match'] for c in report['cases'])
    print(json.dumps(report, indent=1))
    sys.exit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
