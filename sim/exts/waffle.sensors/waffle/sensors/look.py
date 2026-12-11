"""What the real D435 colour imager adds to a clean render: lens blur and colour shading, a tone tweak, sensor noise.

Pure numpy / OpenCV (no Kit), shared by the waffle.sensors extension (Camera.convert) and Isaac standalone scripts
(vla/robot/sim_vla_collect.py) so the ROS twin and the recorded datasets get the same image. Order as in the camera:
optics (blur by depth, lens colour shading) -> auto exposure / white balance (Camera.expose, before this module's
tone()) -> tone -> sensor noise -> JPEG.

Prim attributes (payloads/sensors.usda, from sim/build_robot.py), all optional:
  float3 optics:defocus   (blur_px_per_diopter, focus_m, base_px): Gaussian sigma = base + k * max(0, 1/z - 1/focus)
  float[] optics:shading_rg, optics:shading_bg  R and B gains (G = 1) at radius 0.1, 0.3, 0.5, 0.7, 0.9 (centre 0 ..
          corner 1), interpolated in between: the real camera's R/G, B/G by radius over the render's
  float2 ros:tone         (contrast, saturation) about the frame mean luma / per pixel grey; 1 = unchanged
  float2 noise:rgb        (read_std, shot_gain) in 8-bit counts: sigma(I) = sqrt(read^2 + shot * I)
  bool   noise:bayer      the noise goes on the RGGB mosaic (one colour per photosite) and is demosaiced, as in the
          sensor: the colour noise comes in 2-3 px blobs that survive the 4:2:0 JPEG (per-pixel RGB noise is averaged
          away there; floor colour speckle real 0.75, per-pixel 0.57, Bayer 0.79; 2026-12-09)
  float  noise:chroma_nr  with noise:bayer, share (0-1) of the colour (Cr, Cb) replaced by its 1 px blur: the ISP's
          chroma noise reduction, which leaves the luma grain (gripper plastic 1.47 vs real 1.59) while the colour
          blobs drop to the real level (floor colour speckle 0.89 -> real 0.77)
Auto exposure (meter()) reads the neutral pixels only: a big saturated object (a lying red can) would otherwise pull
the whole frame up and the floor goes white; the real D435 leaves such a frame darker (floor real 124, whole-frame
meter 168, neutral meter 134).
"""
import numpy as np

SIGMAS = (0.0, 0.75, 1.5, 3.0, 6.0)   # blur levels the per-pixel sigma is interpolated between (px)


def defocus(pixels, depth_m, k, focus_m, base=0.0):
    """Blur each pixel by its own sigma(z) = base + k * max(0, 1/z - 1/focus): blend of a few Gaussian levels."""
    import cv2
    if k <= 0 and base <= 0:
        return pixels
    h, w = pixels.shape[:2]
    if depth_m is None:
        depth_m = np.full((h, w), 1e3, np.float32)
    z = np.where(np.isfinite(depth_m) & (depth_m > 0), depth_m, np.float32(1e3)).astype(np.float32, copy=False)
    sigma = np.clip(np.float32(base) + np.float32(k) * np.maximum(np.float32(0), 1 / z - np.float32(1 / focus_m)),
                    0, np.float32(SIGMAS[-1]))
    if sigma.max() < 0.3:
        return pixels
    # the sigma map itself is smoothed a little so a sharp depth edge does not cut a hard seam into the blur
    sigma = cv2.GaussianBlur(sigma, (0, 0), 2.0)
    rows = np.flatnonzero(sigma.max(1) >= 0.3)
    if rows.size == 0:
        return pixels
    pad = int(3 * SIGMAS[-1]) + 1
    r0, r1 = max(0, rows[0] - pad), min(h, rows[-1] + 1 + pad)
    # levels more than 1.5 px above the widest blur in the frame are not used: cap there
    sigma = np.minimum(sigma, np.float32(max(s for s in SIGMAS if s <= sigma.max() + 1.5)))
    band = sigma[r0:r1]
    res = pixels.copy()
    for s0, s1 in zip(SIGMAS, SIGMAS[1:]):
        # each pair of levels blends the pixels between them, inside their bounding box only (the near gripper)
        mask = cv2.inRange(band, s0, float(np.nextafter(np.float32(s1), np.float32(0))) if s1 < SIGMAS[-1] else np.inf)
        x, y, bw, bh = cv2.boundingRect(mask)
        if not bw:
            continue
        y += r0
        reach = int(4 * s1) + 2  # OpenCV's float kernel spans 4 sigma
        a, b, c, d = max(r0, y - reach), min(r1, y + bh + reach), max(0, x - reach), min(w, x + bw + reach)
        src = pixels[a:b, c:d].astype(np.float32)
        inner = (slice(y - a, y - a + bh), slice(x - c, x - c + bw))
        lo = cv2.GaussianBlur(src, (0, 0), s0)[inner] if s0 else src[inner]
        hi = cv2.GaussianBlur(src, (0, 0), s1)[inner]
        box = (slice(y, y + bh), slice(x, x + bw))
        t = (sigma[box] - np.float32(s0)) / np.float32(s1 - s0)
        out = cv2.blendLinear(lo, hi, 1 - t, t)
        # cv2 rounds, so take off almost a half to truncate; the 0.003 keeps whole values whole (blendLinear's 1e-5 loss)
        out = cv2.subtract(out, (0.497, 0.497, 0.497, 0.0), dtype=cv2.CV_8U)
        cv2.copyTo(out, mask[y - r0:y - r0 + bh, x:x + bw], res[box])
    return res


_SHADING = {}


def shading(pixels, rg, bg):
    """Lens colour shading: R and B gains by radius from the image centre (knots at r 0.1 .. 0.9)."""
    h, w = pixels.shape[:2]
    key = (h, w, tuple(rg), tuple(bg))
    if key not in _SHADING:
        yy, xx = np.mgrid[0:h, 0:w]
        r = np.hypot(xx - w / 2, yy - h / 2) / np.hypot(w / 2, h / 2)
        knots = np.linspace(0.1, 0.9, len(rg))
        gr, gb = np.interp(r, knots, rg), np.interp(r, knots, bg)
        _SHADING[key] = np.stack([gr, np.ones_like(gr), gb], -1).astype(np.float32)
    return np.clip(pixels.astype(np.float32) * _SHADING[key], 0, 255).astype(np.uint8)


def tone(pixels, contrast=1.0, saturation=1.0):
    if contrast == 1.0 and saturation == 1.0:
        return pixels
    x = pixels.astype(np.float32)
    grey = x @ np.array([0.299, 0.587, 0.114], np.float32)
    x = grey[..., None] + saturation * (x - grey[..., None])
    mean = float(grey.mean())
    x = mean + contrast * (x - mean)
    return np.clip(x, 0, 255).astype(np.uint8)


def noise(pixels, read_std, shot_gain, rng):
    if read_std <= 0 and shot_gain <= 0:
        return pixels
    x = pixels.astype(np.float32)
    sigma = np.sqrt(read_std ** 2 + shot_gain * x)
    return np.clip(x + rng.standard_normal(x.shape, dtype=np.float32) * sigma, 0, 255).astype(np.uint8)


def bayer_noise(pixels, read_std, shot_gain, rng, chroma_nr=0.0):
    """noise on the RGGB mosaic of an rgb8 image, then demosaiced (OpenCV BayerBG = R at (0, 0)), then chroma_nr of
    the colour channels smoothed (the ISP's chroma noise reduction)"""
    import cv2
    if read_std <= 0 and shot_gain <= 0:
        return pixels
    x = pixels.astype(np.float32); m = np.empty(x.shape[:2], np.float32)
    m[0::2, 0::2] = x[0::2, 0::2, 0]; m[0::2, 1::2] = x[0::2, 1::2, 1]; m[1::2, 0::2] = x[1::2, 0::2, 1]; m[1::2, 1::2] = x[1::2, 1::2, 2]
    m = np.clip(m + rng.standard_normal(m.shape, dtype=np.float32) * np.sqrt(read_std ** 2 + shot_gain * m) + 0.5, 0, 255)
    out = cv2.cvtColor(m.astype(np.uint8), cv2.COLOR_BayerBG2RGB)
    if chroma_nr > 0:   # in float: OpenCV's 8-bit YCrCb round trip moves grey (132, 131, 132) to (132, 130, 133)
        x = out.astype(np.float32)
        lum = x @ np.array([0.299, 0.587, 0.114], np.float32)
        c = x - lum[..., None]                          # colour part, zero on grey
        x = lum[..., None] + c + chroma_nr * (cv2.GaussianBlur(c, (0, 0), 1.0) - c)
        out = np.clip(x + 0.5, 0, 255).astype(np.uint8)
    return out


def meter(pixels):
    """auto exposure reading: mean luma of the neutral pixels (chroma < 24 % of the max channel), all if too few"""
    small = pixels[::4, ::4].astype(np.float32)
    luma = small @ np.array([0.299, 0.587, 0.114], np.float32)
    hi, lo = small.max(2), small.min(2)
    neutral = (hi - lo) < 0.24 * np.maximum(hi, 1.0)
    return float(luma[neutral].mean() if neutral.mean() > 0.2 else luma.mean())


def look(pixels, depth_m, params, rng, exposed=None):
    """Full chain on an rgb8 render. exposed: the auto exposure / white balance step (pixels -> pixels), run between
    the optics and the tone so the exposure sees the blurred frame as the real one does."""
    out = defocus(pixels, depth_m, *params.get('defocus', (0.0, 1.0)))
    if 'shading_rg' in params:
        out = shading(out, params['shading_rg'], params['shading_bg'])
    if exposed is not None:
        out = exposed(out)
    out = tone(out, *params.get('tone', (1.0, 1.0)))
    if params.get('bayer'):
        return bayer_noise(out, *params.get('noise', (0.0, 0.0)), rng, params.get('chroma_nr', 0.0))
    return noise(out, *params.get('noise', (0.0, 0.0)), rng)


def params_of(prim):
    """optics:defocus, ros:tone, noise:rgb of a camera prim (absent ones left out)"""
    p = {}
    for key, attr in (('defocus', 'optics:defocus'), ('tone', 'ros:tone'), ('noise', 'noise:rgb'),
                      ('shading_rg', 'optics:shading_rg'), ('shading_bg', 'optics:shading_bg')):
        if prim.HasAttribute(attr) and prim.GetAttribute(attr).Get() is not None:
            p[key] = tuple(float(v) for v in prim.GetAttribute(attr).Get())
    if prim.HasAttribute('noise:bayer') and prim.GetAttribute('noise:bayer').Get():
        p['bayer'] = True
        if prim.HasAttribute('noise:chroma_nr'):
            p['chroma_nr'] = float(prim.GetAttribute('noise:chroma_nr').Get() or 0.0)
    return p


if __name__ == '__main__':          # self-check: no-op params leave the image alone; blur only where it is near
    rng = np.random.default_rng(0)
    img = (rng.random((48, 64, 3)) * 255).astype(np.uint8)
    assert (look(img, None, {}, rng) == img).all()
    z = np.full((48, 64), 2.0, np.float32); z[:, :32] = 0.05
    b = defocus(img, z, 0.2, 0.4)
    assert (b[:, 48:] == img[:, 48:]).all() and np.abs(b[:, :16].astype(int) - img[:, :16]).mean() > 10
    n = noise(np.full((100, 100, 3), 100, np.uint8), 1.0, 0.05, rng)
    assert abs(n.std() - np.sqrt(1 + 0.05 * 100)) < 0.3
    for c in range(3):                                  # mosaic colour order: a pure colour stays that colour
        x = np.zeros((6, 6, 3), np.uint8); x[..., c] = 200
        assert bayer_noise(x, 0.0, 1e-9, rng)[2, 2].argmax() == c
    flat = np.full((64, 64, 3), 131, np.uint8)            # no colour cast from the mosaic noise or the chroma blur
    assert np.abs(bayer_noise(flat, 2.5, 0.05, np.random.default_rng(1), 0.4).reshape(-1, 3).mean(0) - 131).max() < 0.3
    grey = np.full((40, 40, 3), 100, np.uint8); red = grey.copy(); red[:, :15] = (200, 20, 20)
    assert meter(grey) == meter(red) == 100.0           # a red block does not move the exposure
    print('look.py ok')
