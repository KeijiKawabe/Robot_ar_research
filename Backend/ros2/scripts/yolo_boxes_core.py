"""YOLO で箱を見つける部分と、QR コードの読み取り (ROS に依存しない。color_boxes.py が使う)。

  YoloBoxDetector  YOLO-World (学習なしで言葉から物を探せる YOLO) で「箱らしい物」の枠を出し、
                   枠の中の色でどの箱か (赤・緑・青) を決め、机の上の位置を color_boxes_core と同じ方法で求める
  QrReader         画像の中の QR コードを読む (中身の文字と 4 隅)。カメラの位置を求める基準にも使える

YOLO の使い方:
  学習済みの YOLO-World は、ここで使う小さな箱に「gift box」などの言葉でだいたい枠を付けられるが、
  自信 (conf) は低く、QR コードの紙や布にも枠を付ける。色の名前 (red box など) の区別も当てにならない。そこで
    1. YOLO は「箱の候補の枠」を出すだけに使う (conf は低めに取る)
    2. 枠の中で机と違う色の画素を取り出して輪郭にし、鮮やかな画素の色相で 赤 / 緑 / 青 を決める (色が無ければ捨てる)
    3. 輪郭を机の面に写して大きさと形を確かめる (箱の大きさに合わない物は捨てる)。位置と向きもここで決まる
  の順に絞る。色の範囲 (HSV の H) と箱の大きさは color_boxes.yaml のものを使う。

モデル: 既定は /opt/mangar/models/yolov8s-worldv2.pt (Docker イメージに入っている。無ければ ultralytics が取得する)。
"""
import os

import cv2
import numpy as np

from color_boxes_core import BoxSpec, ColorBoxDetector, ColorConfig

DEFAULT_MODEL = os.environ.get('YOLO_MODEL', '/opt/mangar/models/yolov8s-worldv2.pt')
DEFAULT_PROMPTS = ('gift box', 'box', 'toy block', 'small object', 'christmas present')


def _hue_in(h, lo, hi):
    return (h >= lo) & (h <= hi)


class YoloBoxDetector(ColorBoxDetector):
    """ColorBoxDetector と同じ使い方 (detect) に、2D の検出だけを返す detect2d を足したもの。"""

    def __init__(self, config: ColorConfig, model=DEFAULT_MODEL, prompts=DEFAULT_PROMPTS, conf=0.02, imgsz=1280,
                 min_saturation=60, min_value=30, min_color_fraction=0.15, table_delta=18.0, max_bbox_fraction=0.3):
        super().__init__(config)
        from ultralytics import YOLOWorld       # 重いのでここで読む
        if not os.path.isfile(model):
            model = os.path.basename(model)     # ultralytics に取得させる
        # ultralytics は CLIP の重みを「今いるフォルダーの weights/」に探す (無ければ 340 MB を取りに行く)。
        # イメージにはモデルの横に入れてあるので、読み込む間だけそこへ移る
        cwd, home = os.getcwd(), os.path.dirname(os.path.abspath(model))
        try:
            if os.path.isdir(os.path.join(home, 'weights')):
                os.chdir(home)
            self.model = YOLOWorld(model)
            self.model.set_classes(list(prompts))
        finally:
            os.chdir(cwd)
        self.prompts, self.conf, self.imgsz = list(prompts), conf, imgsz
        self.min_saturation, self.min_value = min_saturation, min_value
        self.min_color_fraction = min_color_fraction      # 枠の中の物の画素のうち、その色の画素の割合の下限
        self.table_delta = table_delta                    # 机の色との差 (Lab) がこれ以上の画素を「物」とみなす
        self.max_bbox_fraction = max_bbox_fraction        # 画像の幅・高さのこの割合より大きい枠は箱ではない (布など)

    # ---- 2D: 枠・輪郭・色 ----------------------------------------------------
    def _object_contour(self, lab, x1, y1, x2, y2):
        """枠の中で、まわり (机) と色が違う画素の輪郭。取れなければ枠の四角。-> ((N, 2), マスク, マスクの左上)"""
        h, w = lab.shape[:2]
        pad = max(6, int(0.35 * max(x2 - x1, y2 - y1)))
        X1, Y1, X2, Y2 = max(0, x1 - pad), max(0, y1 - pad), min(w, x2 + pad), min(h, y2 + pad)
        roi = lab[Y1:Y2, X1:X2].astype(np.float32)
        ring = np.ones(roi.shape[:2], bool)
        ring[y1 - Y1:y2 - Y1, x1 - X1:x2 - X1] = False
        rect = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], np.float64)
        if ring.sum() < 20:
            return rect, None, (X1, Y1)
        table = np.median(roi[ring], axis=0)
        mask = (np.linalg.norm(roi - table, axis=2) > self.table_delta).astype(np.uint8) * 255
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
        # 枠から少しはみ出す分 (影や側面) だけ認める
        m = max(2, int(0.12 * max(x2 - x1, y2 - y1)))
        keep = np.zeros_like(mask)
        keep[max(0, y1 - Y1 - m):y2 - Y1 + m, max(0, x1 - X1 - m):x2 - X1 + m] = 255
        mask &= keep
        res = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = res[0] if len(res) == 2 else res[1]
        if not contours:
            return rect, None, (X1, Y1)
        c = max(contours, key=cv2.contourArea)
        if cv2.contourArea(c) < 0.3 * (x2 - x1) * (y2 - y1):
            return rect, None, (X1, Y1)
        only = np.zeros_like(mask)
        cv2.drawContours(only, [c], -1, 255, -1)
        hull = cv2.convexHull(c).reshape(-1, 2).astype(np.float64) + [X1, Y1]
        return hull, only, (X1, Y1)

    def _color(self, hsv, x1, y1, x2, y2, mask, origin):
        """枠の中の鮮やかな画素の色相で色を決める。-> (ColorSpec | None, 割合)"""
        if mask is not None:
            X1, Y1 = origin
            region = hsv[Y1:Y1 + mask.shape[0], X1:X1 + mask.shape[1]][mask > 0]
        else:
            region = hsv[y1:y2, x1:x2].reshape(-1, 3)
        if len(region) == 0:
            return None, 0.0
        vivid = region[(region[:, 1] >= self.min_saturation) & (region[:, 2] >= self.min_value)]
        best, best_n = None, 0
        for spec in self.config.colors:
            n = sum(int(_hue_in(vivid[:, 0], lo[0], hi[0]).sum()) for lo, hi in spec.hsv)
            if n > best_n:
                best, best_n = spec, n
        frac = best_n / len(region)
        return (best if frac >= self.min_color_fraction else None), frac

    def detect2d(self, bgr, exclude_points=()):
        """exclude_points: この点 (画素) を含む枠は捨てる (QR コードの中心を渡すと、QR の紙を箱の候補にしない)。
        -> [{'bbox': (x1, y1, x2, y2), 'conf', 'prompt', 'color': ColorSpec | None, 'fraction', 'contour': (N, 2)}]
        同じ物に付いた重なった枠は、conf の高いものだけ残す。"""
        res = self.model.predict(bgr, imgsz=self.imgsz, conf=self.conf, verbose=False)[0]
        h, w = bgr.shape[:2]
        boxes = sorted(((float(b.conf), [int(round(float(v))) for v in b.xyxy[0]], int(b.cls)) for b in res.boxes),
                       key=lambda t: -t[0])
        kept = []
        for conf, (x1, y1, x2, y2), cls in boxes:
            x1, y1, x2, y2 = max(0, x1), max(0, y1), min(w, x2), min(h, y2)
            if x2 - x1 < 6 or y2 - y1 < 6:
                continue
            if x2 - x1 > self.max_bbox_fraction * w or y2 - y1 > self.max_bbox_fraction * h:
                continue
            area = (x2 - x1) * (y2 - y1)
            dup = any(x1 <= px <= x2 and y1 <= py <= y2 for px, py in exclude_points)
            for k in ([] if dup else kept):
                a1, b1, a2, b2 = k['bbox']
                inter = max(0, min(x2, a2) - max(x1, a1)) * max(0, min(y2, b2) - max(y1, b1))
                if inter > 0.6 * min(area, (a2 - a1) * (b2 - b1)):
                    dup = True
                    break
            if not dup:
                kept.append({'bbox': (x1, y1, x2, y2), 'conf': conf, 'prompt': res.names[cls]})
        if not kept:
            return []
        blur = cv2.GaussianBlur(bgr, (5, 5), 0)
        lab, hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2LAB), cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
        for k in kept:
            contour, mask, origin = self._object_contour(lab, *k['bbox'])
            color, frac = self._color(hsv, *k['bbox'], mask, origin)
            k.update(contour=contour, color=color, fraction=frac)
        return kept

    # ---- 3D ------------------------------------------------------------------
    def detect(self, bgr, K, D, T_base_cam, table_z=0.0, detections=None):
        """ColorBoxDetector.detect と同じ形で返す。detections に detect2d の結果を渡せば YOLO を回し直さない。"""
        if detections is None:
            detections = self.detect2d(bgr)
        h_img, w_img = bgr.shape[:2]
        found, rejected, count = [], [], {}
        for d in detections:                       # conf の高い順
            spec, pts = d['color'], d['contour']
            x1, y1, x2, y2 = d['bbox']
            if spec is None:
                rejected.append((d['prompt'], '色が分からない (赤・緑・青の画素が少ない)', pts))
                continue
            if self.config.skip_border and (x1 <= 1 or y1 <= 1 or x2 >= w_img - 1 or y2 >= h_img - 1):
                rejected.append((spec.name, '画像の端にかかっている', pts))
                continue
            n = count.get(spec.name, 0)
            if n >= spec.max_count:
                rejected.append((spec.name, f'同じ色の箱は {spec.max_count} 個まで (max_count)', pts))
                continue
            pose = self.locate(spec.box, pts, K, D, T_base_cam, table_z)
            if isinstance(pose, str):
                rejected.append((spec.name, pose, pts))
                continue
            count[spec.name] = n = n + 1
            box = spec.box if n == 1 else BoxSpec(id=f'{spec.box.id}_{n}', size=spec.box.size, color=spec.name,
                                                  label=f'{spec.box.label} {n}' if spec.box.label else '')
            found.append((box.id, box, pose[0], pose[1], pts))
        return found, rejected


# ---------- QR コード ----------

class QrReader:
    """画像の中の QR コードを読む。-> [(中身の文字, 4 隅 (4, 2))]
    4 隅は QR コードを正しい向きで見て 左上, 右上, 右下, 左下 の順 (ArUco と同じ) なので、
    aruco_boxes_core.marker_pose_candidates にそのまま渡せる (大きさは QR の黒い部分の一辺)。
    中身が読めなかった QR (小さい / 欠けている) は文字が '' になる。"""

    def __init__(self):
        # 4.8 以降の QRCodeDetectorAruco のほうが、傾いた QR や複数の QR に強い
        self._det = cv2.QRCodeDetectorAruco() if hasattr(cv2, 'QRCodeDetectorAruco') else cv2.QRCodeDetector()

    def read(self, image):
        try:
            ok, texts, points, _ = self._det.detectAndDecodeMulti(image)
        except cv2.error:
            return []
        if not ok or points is None:
            return []
        out = []
        for text, pts in zip(texts, points):
            pts = np.asarray(pts, dtype=np.float64).reshape(4, 2)
            if not np.all(np.isfinite(pts)) or cv2.contourArea(pts.astype(np.float32)) < 100.0:
                continue
            out.append((str(text), pts))
        return out


def qr_image(text, pixels=400, border=4):
    """テスト・印刷用: QR コードの画像 (白い余白つき)。-> (画像, 黒い部分の一辺が画像の何割か)"""
    code = cv2.QRCodeEncoder_create().encode(text)       # 余白なしの最小の大きさ (1 マス = 1 画素) とは限らない
    ys, xs = np.where(code < 128)
    code = code[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    n = code.shape[0]
    cell = max(1, pixels // (n + 2 * border))
    img = np.full(((n + 2 * border) * cell,) * 2, 255, np.uint8)
    img[border * cell:(border + n) * cell, border * cell:(border + n) * cell] = cv2.resize(
        code, (n * cell, n * cell), interpolation=cv2.INTER_NEAREST)
    return img, n / (n + 2 * border)
