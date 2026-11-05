// Three 场景生命周期：相机、拾取、图层替换和 GPU 资源回收。

import { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { disposeObject, makeDisplay, shouldUpdateOdometry, expireTfFrames } from './objects';
import { makeMarkerSnapshot, expireMarkers } from './markers';
import { goalFromDrag, poseOf } from './decode';
import { isImage, shortType } from './layerKinds';
import { line } from './threeUtils';
import { makeLabel } from './labels';
import { resolveStyle, type LayerStyle, type StyleMap } from './style';
import type { Legend } from './cloudObjects';
import type { Display, Goal, Layer, QueueState, SceneAppearance } from '../api/types';
import { queueRoute } from '../api/queue';
import { sceneDecorations } from './sceneDecorations';
import { displayFor } from '../api/displayFor';
import { CloudHistory } from './cloudHistory';
import { FrameRate } from '../api/frameRate';
import {
  fitRadius,
  placeCamera,
  pointCloudInView,
  selectFitBounds,
  selectNavigationFitBounds,
  updateCameraClipping,
} from './cameraFit';

export type View = '3d' | '2d' | 'follow';
export type Tool = 'view' | 'goal' | 'measure';
export type LayerInfo = {
  count: number;
  legend?: Legend;
  warnings: string[];
  history_frames?: number;
  history_span_seconds?: number;
  scene_rate_hz?: number;
  scene_count?: number;
};
export type Report = {
  errors: Record<string, string>;
  info: Record<string, LayerInfo>;
  render_fps?: number;
};

type Props = {
  layers: Layer[];
  displays: Map<string, Display>;
  visible: Set<string>;
  styles: StyleMap;
  view: View;
  tool: Tool;
  goal?: Goal;
  queue?: QueueState | null;
  frame: string;
  appearance?: SceneAppearance;
  onGoal: (goal: Goal) => void;
  fitKey: number;
  onReport: (report: Report) => void;
};

type SceneState = {
  scene: THREE.Scene;
  perspective: THREE.PerspectiveCamera;
  ortho: THREE.OrthographicCamera;
  camera: THREE.PerspectiveCamera | THREE.OrthographicCamera;
  controls: OrbitControls;
  renderer: THREE.WebGLRenderer;
  objects: Map<string, THREE.Object3D>;
  clouds: Map<string, CloudHistory>;
  renderRate: FrameRate;
  goal: THREE.Group;
  queue: THREE.Group;
  measure: THREE.Group;
  trails: Map<string, THREE.Vector3[]>;
  trailObjects: Map<string, THREE.Object3D>;
  rendered: Map<string, { data: Display; style: string }>;
  retired: THREE.Object3D[];
  errors: Record<string, string>;
  info: Record<string, LayerInfo>;
  viewRadius: number; // 最近一次适配得到的世界包围球半径，单位 m，用于切换视角及深度裁剪。
  autoFit: boolean; // 用户尚未操作视角时，新图层到达会重新适配视图。
  fitSignature: string;
  resize: () => void;
  reportedAt: number; // 统计最多 10 Hz，避免每条点云再次触发面板和整页更新。
};

const ORTHO_HEIGHT = 20; // 正交相机 zoom=1 时可见的纵向范围，单位 m。

// 挂载一个持续存在的 Three 场景，根据 props 更新视角、图层和目标，并把拾取结果交回页面。
export default function SceneView(props: Props) {
  const host = useRef<HTMLDivElement>(null),
    runtime = useRef<SceneState | undefined>(undefined),
    cursor = useRef<HTMLSpanElement>(null),
    measureText = useRef<HTMLSpanElement>(null);
  // 指针事件只注册一次，通过 ref 读取最新 tool、frame 和 onGoal，避免闭包保留旧 props。
  const latest = useRef(props);
  latest.current = props;
  const [fatal, setFatal] = useState('');

  // 统计和自动化诊断共用场景实际状态，渲染帧率与传感器输入频率分别报告。
  const publishReport = (state: SceneState, now: number) => {
    if (now - state.reportedAt < 100) return;
    state.reportedAt = now;
    for (const [id, history] of state.clouds) {
      const info = history.info(now);
      if (info.count > 0 && !pointCloudInView(history.group, state.camera))
        info.warnings.push('点云位于当前视野外，可适配视图，并检查源坐标与 TF');
      state.info[id] = info;
    }
    const canvas = state.renderer.domElement;
    canvas.dataset.layers = [...state.objects.keys()].sort().join(',');
    canvas.dataset.frame = latest.current.frame;
    canvas.dataset.counts = JSON.stringify(
      Object.fromEntries(Object.entries(state.info).map(([id, item]) => [id, item.count])),
    );
    canvas.dataset.histories = JSON.stringify(
      Object.fromEntries(
        Object.entries(state.info).filter(([, item]) => item.history_frames !== undefined),
      ),
    );
    canvas.dataset.errors = JSON.stringify(state.errors);
    canvas.dataset.renderFps = String(state.renderRate.hz(now));
    canvas.dataset.geometries = String(state.renderer.info.memory.geometries);
    canvas.dataset.cameraPose = JSON.stringify({
      position: state.camera.position.toArray(),
      quaternion: state.camera.quaternion.toArray(),
      target: state.controls.target.toArray(),
      zoom: state.camera === state.ortho ? state.ortho.zoom : 1,
    });
    latest.current.onReport({
      errors: { ...state.errors },
      info: { ...state.info },
      render_fps: state.renderRate.hz(now),
    });
  };

  // 按已有对象范围重新摆放相机，3D 与正交俯视共用同一个场景中心和尺寸。
  const placeView = (state: SceneState, center: THREE.Vector3, radius: number) => {
    state.viewRadius = radius;
    state.controls.target.copy(center);
    placeCamera(state.camera, center, radius);
    state.controls.maxDistance = Math.max(220, state.camera.position.distanceTo(center) * 10);
    state.controls.minZoom = Math.min(0.04, state.ortho.zoom / 100);
    state.controls.maxZoom = Math.max(80, state.ortho.zoom * 100);
    state.controls.update();
  };

  // 优先适配非空点云，辅助路径或坐标轴不拉远观察中心；空数据保留已有相机。
  const fitSelection = (state: SceneState) => {
    if (state.camera === state.ortho) {
      const mapIds = new Set(
        latest.current.layers
          .filter((layer) => ['OccupancyGrid', 'SdfMap'].includes(shortType(layer.type)))
          .map((layer) => layer.id),
      );
      const navigation = selectNavigationFitBounds(state.objects, mapIds);
      if (navigation) return navigation;
    }
    return selectFitBounds(
      [...state.clouds].map(([id, history]) => [id, history.group]),
      state.objects,
    );
  };
  const fit = (state: SceneState) => {
    const selection = fitSelection(state);
    if (!selection) return;
    placeView(
      state,
      selection.bounds.getCenter(new THREE.Vector3()),
      'radius' in selection && typeof selection.radius === 'number'
        ? selection.radius
        : fitRadius(selection.bounds),
    );
    state.fitSignature = selection.signature;
  };

  useEffect(() => {
    // 首次挂载时创建 WebGL、相机和 OrbitControls；像素比上限为 2，限制高分屏渲染开销。
    const element = host.current!;
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    } catch {
      setFatal('当前浏览器无法创建 WebGL 场景，请启用硬件加速或使用受支持浏览器。');
      return;
    }
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    // RViz 的颜色分量直接写入显示缓冲，避免默认 sRGB 输出再次提亮点云和 Marker。
    renderer.outputColorSpace = THREE.LinearSRGBColorSpace;
    renderer.setClearColor(
      new THREE.Color().setStyle(
        props.appearance?.background ?? '#000000',
        THREE.LinearSRGBColorSpace,
      ),
    );
    element.appendChild(renderer.domElement);
    renderer.domElement.setAttribute('aria-label', '机器人三维地图，拖动旋转，滚轮缩放');
    renderer.domElement.setAttribute('data-testid', 'scene-canvas');
    const scene = new THREE.Scene(),
      perspective = new THREE.PerspectiveCamera(45, 1, 0.05, 400),
      ortho = new THREE.OrthographicCamera(-10, 10, 10, -10, 0.1, 400);
    // 相机使用 ROS 的 z 向上；地面网格从 Three 默认平面旋转到 xy 平面。
    perspective.up.set(0, 0, 1);
    perspective.position.set(12, -15, 15);
    const controls = new OrbitControls(perspective, renderer.domElement);
    controls.target.set(0, 0, 0);
    controls.enableDamping = true;
    controls.maxDistance = 220;
    controls.minDistance = 1.5;
    controls.minZoom = 0.04;
    controls.maxZoom = 80;
    scene.add(sceneDecorations(props.appearance, props.frame));
    renderer.domElement.dataset.background = props.appearance?.background ?? '#000000';
    renderer.domElement.dataset.gridVisible = String(props.appearance?.grid.visible ?? false);
    const goal = new THREE.Group(),
      queue = new THREE.Group(),
      measure = new THREE.Group();
    scene.add(goal, queue, measure);

    // 容器尺寸改变时同时更新画布像素尺寸和两个相机的投影，再重算投影矩阵。
    const resize = () => {
      const width = element.clientWidth,
        height = element.clientHeight;
      if (!width || !height) return;
      renderer.setSize(width, height);
      const aspect = width / height;
      perspective.aspect = aspect;
      perspective.updateProjectionMatrix();
      ortho.left = (-ORTHO_HEIGHT * aspect) / 2;
      ortho.right = (ORTHO_HEIGHT * aspect) / 2;
      ortho.top = ORTHO_HEIGHT / 2;
      ortho.bottom = -ORTHO_HEIGHT / 2;
      ortho.updateProjectionMatrix();
    };
    const state: SceneState = {
      scene,
      perspective,
      ortho,
      camera: perspective,
      controls,
      renderer,
      objects: new Map(),
      clouds: new Map(),
      renderRate: new FrameRate(),
      trails: new Map(),
      trailObjects: new Map(),
      rendered: new Map(),
      retired: [],
      errors: {},
      info: {},
      goal,
      queue,
      measure,
      viewRadius: 9,
      autoFit: true,
      fitSignature: '',
      reportedAt: -Infinity,
      resize,
    };
    runtime.current = state;
    const observer = new ResizeObserver(resize);
    observer.observe(element);
    resize();
    // 用户一旦拖动、缩放或平移，就不再因新图层到达而自动改变视角。
    controls.addEventListener('start', () => (state.autoFit = false));

    // 选点与当前 ROS frame 的 z=0 参考平面求交，不表示已标定实际地面高度。
    const raycaster = new THREE.Raycaster(),
      plane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
    let start: THREE.Vector3 | undefined,
      downAt: { x: number; y: number } | undefined,
      measuring: THREE.Vector3[] = [];
    // 把指针像素位置归一化为 [-1,1] 的设备坐标，从当前相机发射射线并求与 z=0 地面的交点。
    const pick = (e: PointerEvent) => {
      const rect = renderer.domElement.getBoundingClientRect();
      raycaster.setFromCamera(
        new THREE.Vector2(
          ((e.clientX - rect.left) / rect.width) * 2 - 1,
          (-(e.clientY - rect.top) / rect.height) * 2 + 1,
        ),
        state.camera,
      );
      return raycaster.ray.intersectPlane(plane, new THREE.Vector3());
    };
    // 画测距的两个端点、连线和距离标签；每次测量先释放上一次的对象。
    const drawMeasure = () => {
      while (measure.children.length) {
        const item = measure.children[0];
        measure.remove(item);
        disposeObject(item);
      }
      const dot = (p: THREE.Vector3) => {
        const mesh = new THREE.Mesh(
          new THREE.SphereGeometry(0.08, 12, 8),
          new THREE.MeshBasicMaterial({ color: 0xffd166 }),
        );
        mesh.position.set(p.x, p.y, 0.05);
        measure.add(mesh);
      };
      measuring.forEach(dot);
      if (measuring.length === 2) {
        const [a, b] = measuring;
        measure.add(
          line(
            [
              { ...a, z: 0.05 },
              { ...b, z: 0.05 },
            ],
            0xffd166,
          ),
        );
        const label = makeLabel(a.distanceTo(b).toFixed(2) + ' m', '#ffd166', 0.32);
        label.position.set((a.x + b.x) / 2, (a.y + b.y) / 2, 0.4);
        measure.add(label);
        if (measureText.current)
          measureText.current.textContent =
            '距离 ' +
            a.distanceTo(b).toFixed(2) +
            ' m，dx ' +
            (b.x - a.x).toFixed(2) +
            '，dy ' +
            (b.y - a.y).toFixed(2);
      } else if (measureText.current) {
        measureText.current.textContent = measuring.length ? '再点一次得到距离' : '';
      }
    };
    // 左键按下：目标工具记录起点并捕获指针；其余工具记录屏幕位置用于区分点击与拖动。
    const down = (e: PointerEvent) => {
      if (e.button !== 0) return;
      downAt = { x: e.clientX, y: e.clientY };
      if (latest.current.tool !== 'goal') return;
      const point = pick(e);
      if (point) {
        start = point;
        renderer.domElement.setPointerCapture(e.pointerId);
      }
    };
    // 松开：目标工具由按下和松开交点计算位置与朝向；测距工具在位移小于 4 px 时视为点击。
    const up = (e: PointerEvent) => {
      const tool = latest.current.tool;
      if (tool === 'goal' && start) {
        const end = pick(e);
        if (end) latest.current.onGoal(goalFromDrag(start, end, latest.current.frame));
        start = undefined;
      } else if (
        tool === 'measure' &&
        downAt &&
        Math.hypot(e.clientX - downAt.x, e.clientY - downAt.y) < 4
      ) {
        const point = pick(e);
        if (point) {
          measuring = measuring.length >= 2 ? [point] : [...measuring, point];
          drawMeasure();
        }
      }
      downAt = undefined;
    };
    // 移动：把指针下的地面坐标写入左下角读数，直接改 DOM 避免每次移动触发 React 重渲染。
    let readoutFrame = 0;
    const move = (e: PointerEvent) => {
      if (readoutFrame) return;
      readoutFrame = requestAnimationFrame(() => {
        readoutFrame = 0;
        const point = pick(e);
        if (cursor.current)
          cursor.current.textContent = point
            ? `x ${point.x.toFixed(2)}  y ${point.y.toFixed(2)}`
            : '';
      });
    };
    const leave = () => {
      if (cursor.current) cursor.current.textContent = '';
    };
    renderer.domElement.addEventListener('pointerdown', down);
    renderer.domElement.addEventListener('pointerup', up);
    renderer.domElement.addEventListener('pointermove', move);
    renderer.domElement.addEventListener('pointerleave', leave);

    let lastReport = 0;
    let lastDraw = -Infinity;
    // 渲染跟随浏览器 RAF；历史点云遗忘与 Marker 寿命不依赖下一条消息到达。
    renderer.setAnimationLoop((now) => {
      const current = runtime.current!;
      let expired = false;
      for (const history of current.clouds.values()) expired = history.expire(now) || expired;
      if (latest.current.view === 'follow') {
        // 跟随首个带位姿锚点的图层：相机与目标一起平移，保持当前视角和距离。
        const anchored = [...current.objects.values()].find((o) => o.userData.anchor);
        const anchor = anchored?.userData.anchor as THREE.Vector3 | undefined;
        if (anchor) {
          const delta = new THREE.Vector3(
            anchor.x - controls.target.x,
            anchor.y - controls.target.y,
            anchor.z - controls.target.z,
          ).multiplyScalar(0.2);
          controls.target.add(delta);
          current.camera.position.add(delta);
        }
      }
      controls.update();
      updateCameraClipping(current.camera, controls.target, current.viewRadius);
      for (const [id, object] of current.objects) {
        expireMarkers(object, now);
        const expiredFrames = expireTfFrames(object, now);
        if (expiredFrames && current.info[id]) {
          current.info[id].count -= expiredFrames;
          current.info[id].warnings = ['TF 坐标系已超过显示期限，等待新变换'];
          expired = true;
        }
      }
      // 绘图与逐帧点云消费分开，给网络事件和 React 提交留出主线程时间。
      if (now - lastDraw >= 1000 / 30) {
        lastDraw = now;
        renderer.render(scene, current.camera);
        current.renderRate.mark(now);
      }
      if (expired || now - lastReport >= 500) {
        lastReport = now;
        publishReport(current, now);
      }
      // 替换材质渲染一次后再释放旧引用，避免每帧重复编译相同 shader。
      for (const object of current.retired.splice(0)) disposeObject(object);
    });

    // 卸载时断开尺寸监听与动画循环，释放 controls、场景对象和 renderer，再移除事件监听。
    return () => {
      observer.disconnect();
      cancelAnimationFrame(readoutFrame);
      renderer.setAnimationLoop(null);
      controls.dispose();
      for (const history of state.clouds.values()) {
        scene.remove(history.group);
        history.dispose();
      }
      state.clouds.clear();
      disposeObject(scene);
      for (const object of runtime.current?.retired ?? []) disposeObject(object);
      renderer.dispose();
      // 独立视图切换会重建场景，主动释放旧 WebGL 上下文，避免多次切换耗尽浏览器配额。
      renderer.forceContextLoss();
      renderer.domElement.remove();
      renderer.domElement.removeEventListener('pointerdown', down);
      renderer.domElement.removeEventListener('pointerup', up);
      renderer.domElement.removeEventListener('pointermove', move);
      renderer.domElement.removeEventListener('pointerleave', leave);
      runtime.current = undefined;
    };
  }, []);

  useEffect(() => {
    const state = runtime.current;
    if (!state) return;
    // 切换视角时保留当前观察中心：俯视使用正交相机并改左键为平移，3D 与跟随使用透视相机。
    const { controls } = state;
    const center = controls.target.clone();
    if (props.view === '2d') {
      state.camera = state.ortho;
      state.ortho.up.set(0, 1, 0);
      controls.object = state.ortho;
      controls.enableRotate = false;
      controls.mouseButtons.LEFT = THREE.MOUSE.PAN;
      controls.touches.ONE = THREE.TOUCH.PAN;
    } else {
      state.camera = state.perspective;
      state.perspective.up.set(0, 0, 1);
      controls.object = state.perspective;
      controls.enableRotate = true;
      controls.mouseButtons.LEFT = THREE.MOUSE.ROTATE;
      controls.touches.ONE = THREE.TOUCH.ROTATE;
    }
    placeView(state, center, state.viewRadius);
    state.renderer.domElement.dataset.camera = state.camera.type;
  }, [props.view]);

  useEffect(() => {
    // 复位按钮：重新适配所有显示对象，并恢复自动适配。
    const state = runtime.current;
    if (!state || !props.fitKey) return;
    state.autoFit = true;
    fit(state);
  }, [props.fitKey]);

  useEffect(() => {
    // 目标工具暂停 OrbitControls，防止同一次拖动既改变视角又创建目标。
    if (runtime.current) runtime.current.controls.enabled = props.tool !== 'goal';
  }, [props.tool]);

  useEffect(() => {
    const state = runtime.current;
    if (!state) return;
    // 按图层逐一比较显示对象引用与样式；隐藏或更新的旧对象移出场景，转换错误单独记录到该层。
    const { errors, info } = state;

    // 里程计尾迹在固定坐标系中累积位置，与图层对象分开放置，避免二次应用图层变换。
    const updateTrail = (layer: Layer, object: THREE.Object3D | undefined, style: LayerStyle) => {
      const old = state.trailObjects.get(layer.id);
      if (old) {
        state.scene.remove(old);
        state.retired.push(old);
        state.trailObjects.delete(layer.id);
      }
      const anchor = object?.userData.anchor as THREE.Vector3 | undefined;
      if (!object || !anchor || style.trail <= 0) {
        state.trails.delete(layer.id);
        return;
      }
      const trail = state.trails.get(layer.id) ?? [];
      const last = trail[trail.length - 1];
      if (!last || last.distanceTo(anchor) > 0.03) trail.push(anchor.clone());
      while (trail.length > style.trail) trail.shift();
      state.trails.set(layer.id, trail);
      if (trail.length > 1) {
        const path = line(
          trail.map((p) => ({ x: p.x, y: p.y, z: p.z })),
          style.color,
        );
        state.trailObjects.set(layer.id, path);
        state.scene.add(path);
      }
    };

    // 只替换数据引用或样式发生变化的图层，相机和 renderer 保持稳定。
    for (const layer of props.layers) {
      if (isImage(layer.type)) continue;
      const old = state.objects.get(layer.id),
        data = displayFor(props.displays, layer);
      const style = resolveStyle(layer.type, { ...layer.style, ...props.styles[layer.id] });
      const styleKey = JSON.stringify(style) + (layer.encoding ?? '');
      const shown = props.visible.has(layer.id) && !!data;
      const cached = state.rendered.get(layer.id);
      if (shown && cached?.data === data && cached.style === styleKey) continue;
      // RViz Odometry 的 Keep 1 仍遵循位置和角度阈值；比较上次实际绘制姿态。
      if (
        shown &&
        old &&
        cached?.style === styleKey &&
        shortType(layer.type) === 'Odometry' &&
        !data.error &&
        data.transform &&
        data.message &&
        data.message.header?.frame_id === cached.data.message?.header?.frame_id
      ) {
        const pose = poseOf(data.message);
        if (pose && !shouldUpdateOdometry(old.userData.pose, pose, style)) {
          state.rendered.set(layer.id, { data, style: styleKey });
          continue;
        }
      }
      if (shortType(layer.type) === 'PointCloud2') {
        let history = state.clouds.get(layer.id);
        delete errors[layer.id];
        if (!shown) {
          if (history) {
            state.scene.remove(history.group);
            history.dispose();
            state.clouds.delete(layer.id);
          }
          state.objects.delete(layer.id);
          state.rendered.delete(layer.id);
          delete info[layer.id];
          continue;
        }
        try {
          if (!history) {
            history = new CloudHistory(style);
            state.clouds.set(layer.id, history);
            state.objects.set(layer.id, history.group);
            state.scene.add(history.group);
          }
          const now = performance.now();
          history.setStyle(style, now);
          if (cached?.data !== data) {
            const frameErrors = history.pushBatch(data.batch ?? [data], now);
            if (frameErrors.length) errors[layer.id] = frameErrors.join('；');
          }
          info[layer.id] = history.info(now);
        } catch (err) {
          errors[layer.id] = (err as Error).message;
          // 输入或样式失败时保留有效历史；动画循环继续按原期限清理，避免整层闪空。
          if (history) info[layer.id] = history.info(performance.now());
        }
        state.rendered.set(layer.id, { data, style: styleKey });
        continue;
      }
      if (old) {
        state.scene.remove(old);
        state.retired.push(old);
        state.objects.delete(layer.id);
      }
      delete errors[layer.id];
      delete info[layer.id];
      if (!shown) {
        state.rendered.delete(layer.id);
        updateTrail(layer, undefined, style);
        continue;
      }
      state.rendered.set(layer.id, { data, style: styleKey });
      try {
        let object: THREE.Object3D;
        if (data.type.endsWith('/Marker') || data.type.endsWith('/MarkerArray')) {
          if (data.error || !data.transform) throw new Error(data.error || '缺少 TF');
          object = makeMarkerSnapshot(data);
          info[layer.id] = {
            count: object.children.length,
            warnings: (object.userData.warnings as string[]) ?? [],
          };
        } else {
          const result = makeDisplay(data, layer, style);
          object = result.object;
          info[layer.id] = {
            count: result.count,
            legend: result.legend,
            warnings: result.warnings ?? [],
          };
        }
        state.objects.set(layer.id, object);
        state.scene.add(object);
        if (shortType(layer.type) === 'Odometry') updateTrail(layer, object, style);
      } catch (err) {
        errors[layer.id] = (err as Error).message;
      }
    }
    // 有效数据首次到达才适配；断流后辅助层不能把相机从点云位置拉回原点。
    if (state.autoFit) {
      const selection = fitSelection(state);
      if (
        selection &&
        selection.signature !== state.fitSignature &&
        !(state.fitSignature.startsWith('cloud:') && selection.signature.startsWith('objects:'))
      )
        fit(state);
    }
    publishReport(state, performance.now());
  }, [props.displays, props.layers, props.visible, props.styles]);

  useEffect(() => {
    // 目标草稿变化时释放旧圆环和箭头，以新位置绘制圆环，并由 cos/sin(yaw) 给出朝向。
    const group = runtime.current?.goal;
    if (!group) return;
    while (group.children.length) {
      const item = group.children[0];
      disposeObject(item);
      group.remove(item);
    }
    if (props.goal) {
      const goal = props.goal;
      group.position.set(goal.x, goal.y, 0.03);
      const circle = new THREE.Mesh(
        new THREE.RingGeometry(0.18, 0.24, 40),
        new THREE.MeshBasicMaterial({ color: 0x6bb5ff, side: THREE.DoubleSide }),
      );
      group.add(
        circle,
        new THREE.ArrowHelper(
          new THREE.Vector3(Math.cos(goal.yaw), Math.sin(goal.yaw), 0),
          new THREE.Vector3(),
          1.2,
          0x6bb5ff,
          0.3,
          0.18,
        ),
      );
    }
  }, [props.goal]);

  useEffect(() => {
    // 队列路点：橙色为中间点、绿色为终点，执行中的路点加粗并带编号标签，按顺序连线。
    const group = runtime.current?.queue;
    if (!group) return;
    while (group.children.length) {
      const item = group.children[0];
      disposeObject(item);
      group.remove(item);
    }
    const route = queueRoute(props.queue);
    if (route.length > 1)
      group.add(
        line(
          route.map((item) => ({ x: item.x, y: item.y, z: 0.04 })),
          0xff9f43,
          false,
          undefined,
          0.7,
        ),
      );
    route.forEach((item, index) => {
      const isFinal = props.queue?.final?.id === item.id;
      const active = item.id === props.queue?.active_id;
      const color = isFinal ? 0x2ecc71 : 0xff9f43;
      const holder = new THREE.Group();
      holder.position.set(item.x, item.y, 0.05);
      holder.add(
        new THREE.Mesh(
          new THREE.RingGeometry(active ? 0.26 : 0.18, active ? 0.4 : 0.24, 40),
          new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide }),
        ),
        new THREE.ArrowHelper(
          new THREE.Vector3(Math.cos(item.yaw), Math.sin(item.yaw), 0),
          new THREE.Vector3(),
          0.9,
          color,
          0.25,
          0.15,
        ),
      );
      const label = makeLabel(
        isFinal ? '终 ' + item.id : String(index + 1) + ' ' + item.id,
        '#ffffff',
        0.34,
      );
      label.position.set(0, 0.55, 0.1);
      holder.add(label);
      group.add(holder);
    });
  }, [props.queue]);
  return (
    <div className={'scene tool-' + props.tool} ref={host}>
      <div className="hud hud-readout" aria-live="off">
        <span ref={cursor} data-testid="cursor-readout" />
        <span ref={measureText} data-testid="measure-readout" />
      </div>
      {fatal && <p className="scene-error">{fatal}</p>}
    </div>
  );
}
