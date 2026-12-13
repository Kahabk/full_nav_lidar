"""Floor / obstacle perception.

How the floor mask is built (each step shown in the debug view):
  1. SegFormer (ADE20K) gives per-pixel probabilities. Smoothed over time.
       floor  = floor + rug classes          danger = obstacle + wait classes
  2. Colour model: learns up to FLOOR_COLOR_K floor colours from pixels the model is
     SURE are floor right in front of the robot (handles wood grain, tiles, two-tone).
     Pixels matching any learned colour are added to the floor (fills model drop-outs),
     but never where the model says wall or obstacle.
  3. Anomaly check: pixels the model calls "floor" but whose colour is far from every
     learned floor colour = an object lying on the floor the model missed (shoe, cable,
     box...). Persistent blobs become obstacles. Shadows/reflections are tolerated
     because brightness counts less than colour.
  4. Clean-up: morphology + keep the largest floor region.
"""
import cv2
import numpy as np
import torch
import torch.nn.functional as F
from transformers import SegformerForSemanticSegmentation

import config


def _cfg(name, default):
    return getattr(config, name, default)


class FloorColorModel:
    """A few Lab colour prototypes of the floor, learned online."""

    L_WEIGHT = 0.5      # brightness matters less than colour (lighting, shadows)

    def __init__(self):
        self.protos = []    # list of [lab (3,), weight]
        self.rng = np.random.default_rng(0)

    def reset(self):
        self.protos = []

    @property
    def ready(self):
        return any(w > 0.3 for _, w in self.protos)

    def _dist(self, x, p):
        d = x - p
        return np.sqrt((self.L_WEIGHT * d[..., 0]) ** 2 + d[..., 1] ** 2 + d[..., 2] ** 2)

    def update(self, samples):
        """samples: Nx3 Lab pixels that are confidently floor."""
        thresh = _cfg("FLOOR_COLOR_THRESH", 14.0)
        k_max = _cfg("FLOOR_COLOR_K", 4)
        for pr in self.protos:
            pr[1] *= 0.97                               # slowly forget unseen colours
        if len(samples) < 150:
            self.protos = [pr for pr in self.protos if pr[1] > 0.02]
            return
        if len(samples) > 800:
            samples = samples[self.rng.choice(len(samples), 800, replace=False)]
        if not self.protos:
            self.protos.append([np.median(samples, axis=0), 0.5])
            return
        d = np.stack([self._dist(samples, p) for p, _ in self.protos], axis=1)
        near = d.argmin(1)
        matched = d.min(1) < thresh
        n = len(samples)
        for k, pr in enumerate(self.protos):
            s = samples[matched & (near == k)]
            if len(s) > 20:
                pr[0] = 0.9 * pr[0] + 0.1 * np.median(s, axis=0)
                pr[1] = min(1.0, pr[1] + 0.1 * len(s) / n)
        rest = samples[~matched]
        if len(rest) > 0.15 * n:                       # a new floor colour has appeared
            new = [np.median(rest, axis=0), 0.1 * len(rest) / n]
            if len(self.protos) < k_max:
                self.protos.append(new)
            else:
                i = min(range(len(self.protos)), key=lambda j: self.protos[j][1])
                self.protos[i] = new
        self.protos = [pr for pr in self.protos if pr[1] > 0.02]

    def match(self, lab):
        """Returns (dist, chroma_dist, light_dist) to the nearest floor colour, HxW each."""
        best = chroma = light = None
        for p, _ in self.protos:
            d = lab - p
            c = np.sqrt(d[..., 1] ** 2 + d[..., 2] ** 2)
            l_ = np.abs(d[..., 0])
            t = np.sqrt((self.L_WEIGHT * l_) ** 2 + c ** 2)
            if best is None:
                best, chroma, light = t, c, l_
            else:
                closer = t < best
                best = np.where(closer, t, best)
                chroma = np.where(closer, c, chroma)
                light = np.where(closer, l_, light)
        return best, chroma, light


class FloorSegmenter:
    def __init__(self):
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        self.use_fp16 = self.device == "cuda"
        print(f"[perception] device: {self.device}  fp16: {self.use_fp16}")

        try:
            self.model = (
                SegformerForSemanticSegmentation.from_pretrained(config.MODEL_NAME)
                .to(self.device)
                .eval()
            )
        except Exception as e:
            raise RuntimeError(f"Could not load model '{config.MODEL_NAME}': {e}")

        # ---- label matching ----
        id2label = self.model.config.id2label
        first = {int(i): n.split(",")[0].strip().lower() for i, n in id2label.items()}
        floor_names = {n.lower() for n in config.FLOOR_LABELS}
        danger_names = {n.lower() for n in config.DANGER_LABELS}
        wait_names = {n.lower() for n in config.WAIT_LABELS}

        overlap = floor_names & danger_names
        if overlap:
            print(f"[perception] WARNING: in both floor and danger (danger wins): {overlap}")

        self.floor_ids = [i for i, n in first.items() if n in floor_names]
        self.danger_ids = [i for i,n in first.items() if n in danger_names]
        self.wait_ids = [i for i, n in first.items() if n in wait_names]
        self.wall_ids = [i for i, n in first.items() if n == "wall"]

        known = set(first.values())
        for n in sorted((floor_names | danger_names) - known):
            print(f"[perception] WARNING: label '{n}' does not exist in this model")
        if not self.floor_ids:
            raise RuntimeError("No floor classes matched. Check FLOOR_LABELS vs model labels.")

        print(f"[perception] floor : {[first[i] for i in self.floor_ids]}")
        print(f"[perception] wait  : {[first[i] for i in self.wait_ids]}")

        long = dict(device=self.device, dtype=torch.long)
        self.floor_ids_t = torch.tensor(self.floor_ids, **long)
        self.danger_ids_t = torch.tensor(self.danger_ids, **long)
        self.wait_ids_t = torch.tensor(self.wait_ids, **long)
        self.wall_ids_t = torch.tensor(self.wall_ids, **long)

        self.mean = torch.tensor([0.485, 0.456, 0.406], device=self.device).view(1, 3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225], device=self.device).view(1, 3, 1, 1)

        k = _cfg("MORPH_KERNEL", 5)
        self.kernel = np.ones((k, k), np.uint8)
        self.colors = FloorColorModel()
        self.turning = False
        self.reset()

    def reset(self):
        """Clear temporal state (call on 'g' key / camera change)."""
        self.avg = {}
        self.avg_anom = None
        self.colors.reset()
        self.danger_count = 0
        self.danger_active = False
        self.debug = {}

    def set_turning(self, turning):
        """While spinning the view moves fast: trust the newest frame more (less ghosting)."""
        self.turning = bool(turning)

    # ------------------------------------------------------------
    def _alpha(self):
        return _cfg("TURN_ALPHA", 0.9) if self.turning else config.TEMPORAL_ALPHA

    def _smooth(self, key, new):
        old = self.avg.get(key)
        if old is not None and old.shape == new.shape:
            a = self._alpha()
            new = a * new + (1 - a) * old
        self.avg[key] = new
        return new

    @staticmethod
    def _largest_component(mask):
        n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if n <= 1:
            return mask
        biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        return (lab == biggest).astype(np.uint8) * 255

    @staticmethod
    def _drop_small(mask_bool, min_area):
        m = mask_bool.astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        keep = np.zeros(n, bool)
        keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= min_area
        return keep[lab]

    def _update_danger_state(self, ratio):
        """Hysteresis + confirmation frames to stop flicker."""
        on = _cfg("DANGER_CLOSE_RATIO", 0.12)
        off = _cfg("DANGER_CLEAR_RATIO", on * 0.5)
        need = _cfg("DANGER_CONFIRM_FRAMES", 3)
        if ratio > on:
            self.danger_count += 1
            if self.danger_count >= need:
                self.danger_active = True
        elif ratio < off:
            self.danger_count = 0
            self.danger_active = False
        return self.danger_active

    @staticmethod
    def _up(t, size):
        return F.interpolate(t, size=size, mode="bilinear", align_corners=False)[0, 0].cpu().numpy()

    def _class_prob(self, probs, ids_t, n):
        if n:
            return probs[:, ids_t].sum(1, keepdim=True)
        return torch.zeros_like(probs[:, :1])

    # ------------------------------------------------------------
    @staticmethod
    def _below_floor_line(seg_floor):
        """Rows a colour-matched pixel may occupy: at or below the top edge of the model's
        floor (spread a little sideways). Floor can't climb walls/doors of the same colour."""
        h, w = seg_floor.shape
        has = seg_floor.any(axis=0)
        top = np.where(has, seg_floor.argmax(axis=0), h).astype(np.float32)
        k = max(3, int(_cfg("COLOR_SIDE_SPREAD", 0.08) * w) | 1)
        top = cv2.erode(top[None, :], np.ones((1, k), np.uint8))[0]   # min over neighbours
        top -= _cfg("COLOR_UP_MARGIN", 0.02) * h
        return np.arange(h)[:, None] >= top[None, :]

    def _color_step(self, frame_bgr, floor_np, seg_floor, wall_bin, danger_bin):
        """Learn floor colours, return (extra_floor, anomaly) bool masks."""
        h, w = floor_np.shape
        lab = cv2.cvtColor(cv2.GaussianBlur(frame_bgr, (5, 5), 0),
                           cv2.COLOR_BGR2LAB).astype(np.float32)

        # learn only from pixels the model is sure about, in front of the robot
        rw = _cfg("ROBOT_WIDTH_FRAC", 0.30)
        r0 = int((1.0 - _cfg("FLOOR_SEED_ROWS", 0.30)) * h)
        c0, c1 = max(0, int((0.5 - rw) * w)), min(w, int((0.5 + rw) * w))
        conf = floor_np[r0:, c0:c1] > _cfg("FLOOR_SEED_CONF", 0.8)
        self.colors.update(lab[r0:, c0:c1][conf])

        none = np.zeros((h, w), bool)
        if not self.colors.protos:
            return none, none
        dist, chroma, light = self.colors.match(lab)
        extra = (dist < _cfg("FLOOR_COLOR_THRESH", 14.0)) & ~wall_bin & ~danger_bin \
            & self._below_floor_line(seg_floor)

        anomaly = none
        if _cfg("FLOOR_ANOMALY", True) and self.colors.ready:
            raw = (floor_np > 0.5) & (
                (chroma > _cfg("ANOMALY_CHROMA", 22.0)) | (light > _cfg("ANOMALY_LIGHT", 70.0)))
            self.avg_anom = raw.astype(np.float32) if self.avg_anom is None or \
                self.avg_anom.shape != raw.shape else \
                self._alpha() * raw + (1 - self._alpha()) * self.avg_anom
            anomaly = self.avg_anom > 0.5          # must persist a few frames
            anomaly = cv2.morphologyEx(anomaly.astype(np.uint8), cv2.MORPH_OPEN, self.kernel) > 0
            anomaly = self._drop_small(anomaly, _cfg("ANOMALY_MIN_AREA", 0.004) * h * w)
        return extra, anomaly

    # ------------------------------------------------------------
    @torch.inference_mode()
    def segment(self, frame_bgr):
        """
        Returns (floor_mask, danger_mask, danger_close)
          floor_mask  : uint8 HxW, 255 = walkable
          danger_mask : uint8 HxW, 255 = anything to avoid
          danger_close: True only for WAIT labels (person/animal/stairs) close ahead
        Bad frame -> (None, None, True)  (fail-safe: caller must stop the robot)
        self.debug holds the individual layers for the debug view.
        """
        if frame_bgr is None or frame_bgr.size == 0:
            return None, None, True

        h, w = frame_bgr.shape[:2]

        small = cv2.resize(frame_bgr, (config.MODEL_INPUT_W, config.MODEL_INPUT_H),
                           interpolation=cv2.INTER_AREA)
        rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)
        x = torch.from_numpy(rgb).to(self.device).permute(2, 0, 1).unsqueeze(0).float() / 255.0
        x = (x - self.mean) / self.std
        if self.use_fp16:
            x = x.half()

        with torch.autocast(self.device, enabled=self.use_fp16):
            logits = self.model(pixel_values=x).logits

        probs = F.softmax(logits.float(), dim=1)
        layers = {
            "floor": self._class_prob(probs, self.floor_ids_t, len(self.floor_ids)),
            "danger": self._class_prob(probs, self.danger_ids_t, len(self.danger_ids)),
            "wait": self._class_prob(probs, self.wait_ids_t, len(self.wait_ids)),
            "wall": self._class_prob(probs, self.wall_ids_t, len(self.wall_ids)),
        }
        # smooth at model resolution (cheap), then upscale
        up = {k: self._up(self._smooth(k, v), (h, w)) for k, v in layers.items()}
        floor_np = up["floor"]

        danger_bin = up["danger"] > _cfg("DANGER_THRESH", 0.4)
        wait_bin = up["wait"] > _cfg("DANGER_THRESH", 0.4)
        wall_bin = up["wall"] > 0.35
        seg_floor = (floor_np > _cfg("FLOOR_THRESH", 0.5)) & ~danger_bin

        extra = anomaly = np.zeros((h, w), bool)
        if _cfg("FLOOR_COLOR_ASSIST", True):
            extra, anomaly = self._color_step(frame_bgr, floor_np, seg_floor,
                                             wall_bin, danger_bin)

        floor_bin = (seg_floor | extra) & ~anomaly
        danger_bin = danger_bin | anomaly

        floor_mask = floor_bin.astype(np.uint8) * 255
        floor_mask = cv2.morphologyEx(floor_mask, cv2.MORPH_OPEN, self.kernel)
        floor_mask = cv2.morphologyEx(floor_mask, cv2.MORPH_CLOSE, self.kernel)
        if _cfg("KEEP_LARGEST_FLOOR", True):
            floor_mask = self._largest_component(floor_mask)
        danger_mask = danger_bin.astype(np.uint8) * 255

        # ---- WAIT check: only people / pets / stairs in the robot's path ----
        rw = _cfg("ROBOT_WIDTH_FRAC", 0.30)
        top = int(_cfg("ROI_TOP", 0.45) * h)
        left = int((0.5 - 0.6 * rw) * w)
        right = int((0.5 + 0.6 * rw) * w)
        w_roi = wait_bin[top:, left:right]
        ratio = float(w_roi.mean()) if w_roi.size else 0.0
        danger_close = self._update_danger_state(ratio)

        self.debug = {"seg_floor": seg_floor, "color_floor": extra & ~seg_floor,
                      "anomaly": anomaly, "wall": wall_bin, "wait": wait_bin,
                      "n_colors": len(self.colors.protos)}
        return floor_mask, danger_mask, danger_close

    # ------------------------------------------------------------
    def labeled_view(self, frame_bgr, floor_mask, danger_mask):
        """Live segmentation overlay: colored masks with class labels at each region centroid.
        No bounding boxes — labels float over the mask itself."""
        d = self.debug
        h, w = frame_bgr.shape[:2]
        overlay = np.zeros_like(frame_bgr)

        # (mask_array, BGR_color, label_text)  — order = paint priority (last wins)
        segments = []
        if d:
            segments.append((d.get("wall", np.zeros((h, w), bool)),  (200, 100,   0), "wall"))
            segments.append(((floor_mask > 0) & d.get("seg_floor", np.zeros((h, w), bool)),
                             (0, 200,   0), "floor"))
            cf = d.get("color_floor")
            if cf is not None:
                segments.append(((floor_mask > 0) & cf, (0, 220, 220), "floor+color"))
            an = d.get("anomaly")
            if an is not None:
                segments.append((an,                     (220,   0, 220), "object"))
            wt = d.get("wait")
            if wt is not None:
                segments.append((wt,                     (0, 220, 255), "person/pet"))
            segments.append((danger_mask > 0,            (0,   0, 220), "danger"))
        else:
            segments.append((floor_mask  > 0, (0, 200,   0), "floor"))
            segments.append((danger_mask > 0, (0,   0, 220), "danger"))

        for mask_bool, color, _ in segments:
            overlay[mask_bool] = color

        out = cv2.addWeighted(frame_bgr, 0.55, overlay, 0.45, 0)

        # labels on top of the blended image, one per connected region
        min_area = int(0.0015 * h * w)
        for mask_bool, color, label in segments:
            m8 = mask_bool.astype(np.uint8)
            cnts, _ = cv2.findContours(m8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts:
                if cv2.contourArea(cnt) < min_area:
                    continue
                M = cv2.moments(cnt)
                if M["m00"] == 0:
                    continue
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
                (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)
                tx, ty = cx - tw // 2, cy + th // 2
                cv2.rectangle(out, (tx - 3, ty - th - 3), (tx + tw + 3, ty + 3), (0, 0, 0), -1)
                cv2.putText(out, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX,
                            0.48, color, 1, cv2.LINE_AA)

        if d:
            cv2.putText(out, f"floor colours: {d.get('n_colors', 0)}",
                        (5, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        return out

    # ------------------------------------------------------------
    def debug_image(self, frame_bgr, floor_mask, danger_mask):
        """Colour-coded view of WHY each pixel is floor or not.
        green = model floor, cyan = floor added by colour, magenta = object on floor
        (colour anomaly), red = obstacle/danger, yellow = wait class, blue = wall."""
        out = frame_bgr.copy()
        d = self.debug
        if not d:
            return out
        layer = np.zeros_like(out)
        layer[d["wall"]] = (255, 0, 0)
        layer[danger_mask > 0] = (0, 0, 255)
        layer[(floor_mask > 0) & d["seg_floor"]] = (0, 200, 0)
        layer[(floor_mask > 0) & d["color_floor"]] = (255, 255, 0)
        layer[d["anomaly"]] = (255, 0, 255)
        layer[d["wait"]] = (0, 255, 255)
        out = cv2.addWeighted(out, 0.55, layer, 0.45, 0)
        cv2.putText(out, f"floor colours learned: {d['n_colors']}", (5, out.shape[0] - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        return out
