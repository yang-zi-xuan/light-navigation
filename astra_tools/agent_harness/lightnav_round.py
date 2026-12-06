"""Archive exact LightNav input and per-round pointing on the decision journal worker."""
import hashlib
import io
import math
import os
from pathlib import Path
import threading

from .decision_journal import DecisionJournal


def marked_jpeg(jpeg, pointing, stop=False):
    from PIL import Image, ImageDraw

    image = Image.open(io.BytesIO(jpeg)).convert("RGB")
    pen = ImageDraw.Draw(image)
    data = pointing if isinstance(pointing, dict) else {}
    geometry_ok = list(image.size) == data.get("frame_size")
    labels = []
    for idx, (key, color) in enumerate((("apos", "#ffb454"), ("opos", "#6ee7b7"))):
        state = data.get(key + "_state") or "absent"
        point = data.get(key + "_px")
        valid = (isinstance(point, (list, tuple)) and len(point) == 2 and
                 all(type(x) in (float, int) and math.isfinite(x) for x in point))
        marker = state == "point" and geometry_ok and valid
        marker = marker and 0 <= point[0] < image.width and 0 <= point[1] < image.height
        if marker:
            x, y = point
            r = 6 + 4 * idx
            pen.ellipse((x-r, y-r, x+r, y+r), outline=color, width=3)
            pen.line((x-r-3, y, x+r+3, y), fill=color)
            pen.line((x, y-r-3, x, y+r+3), fill=color)
            label = "%s (%.1f, %.1f)" % (key.upper(), x, y)
        else:
            label = key.upper() + " " + ("invalid geometry" if state == "point" else str(state))
        if data.get(key + "_clamped"):
            label += " [edge]"
        labels.append((label, color))
    # The footer is outside the source image, preserving its pixel coordinates.
    canvas = Image.new("RGB", (image.width, image.height + 38), (20, 22, 24))
    canvas.paste(image, (0, 0))
    draw = ImageDraw.Draw(canvas)
    for i, (label, color) in enumerate(labels):
        draw.text((4, image.height + 2 + i * 16), label, fill=color)
    if stop:
        draw.text((max(0, image.width - 35), image.height + 2), "STOP", fill="white")
    output = io.BytesIO()
    canvas.save(output, "JPEG", quality=92)
    return output.getvalue()


class RoundArchive(DecisionJournal):
    def __init__(self, root=None):
        super().__init__("lightnav-round", root=root, archive_model="lightnav", max_queue=64)
        self._originals = {}

    def __call__(self, record, jpeg):
        data = dict(record)
        seq = data.pop("seq")
        data.update(inference_sequence=seq, attempt_id="round-%s" % seq)
        data.setdefault("task_id", data["request_id"])
        return self.emit_with_images("lightnav.round", (jpeg,), **data)

    def _run(self):
        try:
            tid = threading.get_native_id()
            target = Path("/sys/fs/cgroup/cpu/astra-%d/background/tasks" % os.getuid())
            if os.access(str(target), os.W_OK):
                target.write_text(str(tid))
            else:
                os.setpriority(os.PRIO_PROCESS, tid, 8)
        except (OSError, AttributeError):
            pass
        super()._run()

    def _write(self, record, health_only=False, images=(), image_bytes=0):
        if record.get("event") == "lightnav.round" and images:
            record["input_sha256"] = hashlib.sha256(images[0]).hexdigest()
            try:
                overlay = marked_jpeg(images[0], record.get("pointing"), record.get("stop", False))
            except Exception as exc:
                record["annotation_status"] = "failed:" + type(exc).__name__
            else:
                images = (images[0], overlay)
                image_bytes += len(overlay)
                record["annotation_status"] = "saved"
                record["image_mime_types"] = ("image/jpeg", "image/jpeg")
        return super()._write(record, health_only, images, image_bytes)

    def _save_images(self, directory, images, mime_types):
        super()._save_images(directory, images, mime_types)
        # Repeated JPEGs in the same retained journal part share an inode.
        part = directory.parent
        if getattr(self, "_image_part", None) != part:
            self._originals.clear()
            self._image_part = part
        digest = hashlib.sha256(images[0]).digest()
        path = directory / "01.jpg"
        original = self._originals.setdefault(digest, path)
        if original != path and original.exists():
            duplicate = directory / ".original-link"
            try:
                os.link(original, duplicate)
                os.replace(duplicate, path)
            except OSError:
                if duplicate.exists():
                    duplicate.unlink()
