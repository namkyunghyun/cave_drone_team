"""뒤에서 따라가는 화면과 동굴 지도: 카메라 8대 영상 -> 신경망 거리 -> 3차원 표면 -> 드론 뒤 시점.
위치는 아직 드론의 추정 위치(odom, LiDAR로 구한 값)를 빌린다. 진짜 동굴은 렌즈에 비친 영상과 '정답' 칸을 그릴 때만 쓴다.
  python vision/chase.py data/flight_rescue_easy_s40308_e0.npz 시작초 끝초 [이름] [--truth: 예측 대신 정답 거리(한계 확인용)] [--old: 예전의 조각 겹치기 화면]"""
import json, sys
from collections import deque
from pathlib import Path
import imageio.v2 as imageio, numpy as np, torch
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, str(Path(__file__).parent)); sys.path.insert(1, str(Path(__file__).resolve().parents[1]))
from agents.team1 import FREE_T, OCC_T, VoxelMap
from cameras import C2B, HALF, FAR, NAMES, NEAR, OFFSET, ROOT, SIZE, Renderer, cave, pixel_rays
from cavesim.api import body_rotation
from net import Net
from fusion import Fusion
H = SIZE // 2; W_, H_ = 960, 720; KEEP, KEY_M = 14, 0.8          # 기억할 묶음 수, 묶음 사이 거리(m)
RAYS = pixel_rays(H)
DIRS = np.stack([r @ c.T for r, c in zip(RAYS, C2B)])            # 몸통 좌표, 앞 방향 거리 1일 때

VS = """#version 330
uniform mat4 mvp; uniform vec3 eye; in vec3 pos; in vec3 cam; in vec2 uv; out vec2 t; out vec3 w; out vec3 c; out float z;
void main(){ t=uv; w=pos; c=cam; gl_Position=mvp*vec4(pos,1.0); z=gl_Position.w; }"""
FS = """#version 330
uniform sampler2D img; uniform vec3 eye; uniform float age; in vec2 t; in vec3 w; in vec3 c; in float z; layout(location=0) out vec4 o; layout(location=1) out float oz;
void main(){
  vec3 g=normalize(cross(dFdx(w),dFdy(w))); vec3 a=c-w, b=eye-w; float d=length(a);
  if(dot(g,a)*dot(g,b)<0.0) discard; oz=z;                       // 찍힌 쪽의 뒷면: 벽 너머에서는 속이 보이게
  vec3 k=pow(texture(img,t).rgb,vec3(2.2))*(1.0+.09*d*d);        // 드론 조명이 멀수록 어두워진 만큼 되돌린다
  o=vec4(pow(clamp(k*.42,0.,1.),vec3(1./2.2)),1.0);
  gl_FragDepth=clamp((z+.12*d+.04*age)/90.0,0.,1.); }            // 겹치면 가까이서, 최근에 찍은 것을 쓴다"""


def view_matrix(eye, look, half, w, h):
    f = look - eye; f /= np.linalg.norm(f); r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, f)
    V = np.eye(4); V[:3, :3] = [r, u, -f]; V[:3, 3] = -V[:3, :3] @ eye
    P = np.array([[h / w / half, 0, 0, 0], [0, 1 / half, 0, 0], [0, 0, -(FAR + NEAR) / (FAR - NEAR), -2 * FAR * NEAR / (FAR - NEAR)], [0, 0, -1, 0]])
    return P @ V, np.stack([r, -u, f], 1)


class Chase:
    def __init__(self, ctx):
        self.ctx = ctx; self.prog = ctx.program(VS, FS); self.frames = deque()
        self.fbo = ctx.framebuffer([ctx.texture((W_, H_), 4), ctx.texture((W_, H_), 1, dtype="f4")], ctx.depth_renderbuffer((W_, H_)))
        i = np.arange(8 * H * H).reshape(8, H, H); a, b, c, d = i[:, :-1, :-1], i[:, :-1, 1:], i[:, 1:, :-1], i[:, 1:, 1:]
        self.tri = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([b, d, c], -1).reshape(-1, 3)])
        g = (np.arange(H) + .5) / H; x, y = np.meshgrid(g, g)
        self.uv = np.stack([np.stack([(k % 4 + x) / 4, (k // 4 + y) / 2], -1) for k in range(8)]).reshape(-1, 2)

    def add(self, rgb, dep, pos, R):
        """찍은 묶음 하나를 표면 조각으로 바꿔 기억한다. 거리가 뚝 끊긴 곳은 잇지 않는다."""
        pts = (DIRS * dep[..., None] + OFFSET[:, None, None]).reshape(-1, 3) @ R.T + pos
        d = dep.reshape(-1)[self.tri]; keep = (d.max(1) / d.min(1) < 1.22) & (d.max(1) < 22)
        data = np.hstack([pts, np.repeat(OFFSET @ R.T + pos, H * H, 0), self.uv]).astype("f4")
        atlas = np.vstack([np.hstack(rgb[:4]), np.hstack(rgb[4:])])
        tex = self.ctx.texture((atlas.shape[1], atlas.shape[0]), 3, np.ascontiguousarray(atlas).tobytes())
        vb, ib = self.ctx.buffer(data.tobytes()), self.ctx.buffer(self.tri[keep].astype("i4").tobytes())
        self.frames.append((self.ctx.vertex_array(self.prog, [(vb, "3f 3f 2f", "pos", "cam", "uv")], ib), tex, vb, ib))
        if len(self.frames) > KEEP:
            for x in self.frames.popleft(): x.release()

    def draw(self, eye, look, half=.75):
        M, C = view_matrix(eye, look, half, W_, H_)
        self.fbo.use(); self.fbo.clear(.05, .055, .07); self.prog["mvp"].write(M.T.astype("f4").tobytes()); self.prog["eye"] = tuple(eye); self.prog["img"] = 5
        for k, (vao, tex, *_) in enumerate(self.frames):
            self.prog["age"] = float(len(self.frames) - 1 - k); tex.use(5); vao.render()
        self.z = np.frombuffer(self.fbo.read(components=1, attachment=1, dtype="f4"), "f4").reshape(H_, W_)[::-1]
        return np.frombuffer(self.fbo.read(components=3), "u1").reshape(H_, W_, 3)[::-1].copy(), M


def drone_overlay(im, M, pos, R):
    """드론은 항상 보이게 위에 그린다(간단한 쿼드콥터 모양)."""
    d = ImageDraw.Draw(im, "RGBA")
    def px(p):
        q = M @ np.r_[R @ np.asarray(p, float) + pos, 1]; return ((q[0] / q[3] + 1) / 2 * W_, (1 - q[1] / q[3]) / 2 * H_)
    tips = [(s * .26, t * .26, .03) for s in (1, -1) for t in (1, -1)]
    for t in tips: d.line([px((0, 0, 0)), px(t)], fill=(30, 32, 38, 255), width=7)
    for t in tips:
        ring = [px((t[0] + .17 * np.cos(a), t[1] + .17 * np.sin(a), .06)) for a in np.linspace(0, 2 * np.pi, 28)]
        d.polygon(ring, fill=(190, 215, 255, 90), outline=(225, 235, 255, 255) if t[0] < 0 else (255, 190, 90, 255))
    box = [px(p) for p in ((.15, .07, .05), (.15, -.07, .05), (-.15, -.07, .05), (-.15, .07, .05))]
    d.polygon(box, fill=(60, 66, 78, 255), outline=(230, 235, 245, 255)); return im


def font(s):
    return ImageFont.truetype("/System/Library/Fonts/AppleSDGothicNeo.ttc", s)


def top_map(vm, trail, pos, n=360, span=45.0):
    """위에서 본 지도: 드론 높이 둘레(±2 m) 칸에서 바위와 빈 곳."""
    c = VoxelMap.cell(pos); k = int(span / .5); L = vm.crop(c - [k, k, 4], np.array([2 * k, 2 * k, 9]))
    rock, free = (L >= OCC_T).sum(2), (L <= FREE_T).sum(2)
    a = np.full((2 * k, 2 * k, 3), (24, 27, 34), "u1"); a[free > 0] = (70, 84, 104); a[(rock > 0) & (free < 4)] = (236, 226, 205)
    im = Image.fromarray(a[::-1, ::-1]).resize((n, n), 0); d = ImageDraw.Draw(im); s = n / (2 * k)
    xy = lambda p: (n - (p[1] / .5 - c[1] + k) * s, n - (p[0] / .5 - c[0] + k) * s)
    if len(trail) > 1: d.line([xy(p) for p in trail], fill=(255, 150, 60), width=2)
    x, y = xy(pos); d.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(255, 90, 60)); return im


def points(dep, pos, R, rng):
    """거리 영상에서 지도에 넣을 점: 표면(20 m까지)과 그 앞의 빈 곳(12 m까지)."""
    s = slice(None, None, 2); d, u = dep[:, s, s], DIRS[:, s, s]; ln = np.linalg.norm(u, axis=-1); r = d * ln; o = OFFSET[:, None, None]
    hit = (o + u * d[..., None])[r < 20]
    t = (np.arange(30) + rng.random()) * .4; far = np.minimum(r, 12) - .5
    f = (o[..., None, :] + (u / ln[..., None])[..., None, :] * t[:, None])[t < far[..., None]]
    return f @ R.T + pos, hit @ R.T + pos


def compare(a, b):
    """지도 a(카메라)와 기준 b(정답 거리로 같은 방법으로 만든 지도)의 겉면이 0.5 m(이웃 칸) 안에서 맞는 비율."""
    from scipy.spatial import cKDTree
    pa, pb = (VoxelMap.centre(np.argwhere(m.L >= OCC_T) + m.c0) for m in (a, b))
    da, db = cKDTree(pb).query(pa)[0], cKDTree(pa).query(pb)[0]
    return {"카메라 지도 바위 칸": len(pa), "기준 지도 바위 칸": len(pb), "맞게 그린 비율(%)": 100 * float((da < .75).mean()),
            "빠짐없이 그린 비율(%)": 100 * float((db < .75).mean()), "겉면 오차 중앙(m)": float(np.median(da)), "겉면 오차 90%(m)": float(np.percentile(da, 90))}


def view_score(z, t, front):
    """뒤 시점 화면이 실제 동굴을 같은 자리에서 본 것과 얼마나 같은가: 빈 픽셀, 거리 오차, 25% 넘게 틀린 픽셀, 끊긴 이웃(실제와 비교)."""
    m = np.isfinite(t) & (t < 20) & (front > 0) & (t > .3); e = np.abs(z - t)[m & (z > .06)] / t[m & (z > .06)]
    cut = lambda a: float((np.abs(np.diff(np.log(np.clip(a, .05, 60)), axis=1)) > .15).mean() * 100)
    return [100 * float((z[m] <= .06).mean()), 100 * float(np.median(e)) if len(e) else np.nan, 100 * float((e > .25).mean()) if len(e) else np.nan, cut(z), cut(np.where(np.isfinite(t), t, 60))] if m.sum() > 1000 else [np.nan] * 5


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]; truth = "--truth" in sys.argv
    f = np.load(args[0]); t0, t1 = float(args[1]), float(args[2]); name = args[3] if len(args) > 3 else "chase"
    dev = "mps"; net = Net().to(dev); net.load_state_dict(torch.load(ROOT / "out/net.pt", map_location=dev)); net.eval()
    lens = cave("rescue_easy" if "rescue_easy" in args[0] else "rescue_hard"); ref = Renderer((480, 360), lens.ctx); m = np.load(ROOT / "maps" / ("rescue_easy" if "rescue_easy" in args[0] else "rescue_hard") / "mesh.npz"); ref.add(m["vertices"].astype(float), m["faces"])
    old = "--old" in sys.argv; ch = Chase(lens.ctx) if old else Fusion(lens.ctx, view_matrix); view = []; cams, gt = VoxelMap(), VoxelMap(); rng = np.random.default_rng(0)
    ks = np.flatnonzero((f["t"] >= t0) & (f["t"] < t1)); out = imageio.get_writer(ROOT / f"out/{name}.mp4", fps=10, quality=6, macro_block_size=8)
    who = "--person" in sys.argv; hit, found_at = None, None
    if who:                                                       # 마네킹을 실제 자리에 그리고, 찾는 것은 신경망이 한다
        from person import Finder, decode, put
        s_ = next(q for q in json.loads((ROOT / "maps/rescue_easy/truth.json").read_text())["artifacts"] if q["type"] == "survivor")
        for r_ in (lens, ref): put(r_, "survivor", np.array(s_["pos"], float), s_.get("yaw", 0.))
        eye = Finder().to(dev); eye.load_state_dict(torch.load(ROOT / "out/person.pt", map_location=dev)); eye.eval()
    last, trail, errs, heading, F1, F2 = None, [], [], None, font(22), font(17)
    for j, k in enumerate(ks):
        tp, tR, op = f["true_pos"][k], f["true_R"][k], f["odom_pos"][k]; oR = body_rotation(*f["rpy"][k]); trail.append(op)
        if j % 2 == 0:                                            # 카메라는 1초에 5번
            rgb, td, _ = lens.rig(tp, tR); td = np.minimum(td, 60)[:, ::2, ::2]
            x = torch.tensor(rgb).to(dev).float().permute(0, 3, 1, 2)[None] / 255
            with torch.no_grad(): d = net((x + torch.randn_like(x) * .02).clamp(0, 1))[0][0].exp().cpu().numpy()
            if truth: d = td
            if who:
                with torch.no_grad(): sc, at = decode(*eye(x[0]), np.arange(8))
                i = int(sc.argmax()); far = float(np.linalg.norm(at[i])); hit = None
                if sc[i] > .5 and far < 8:
                    q_ = C2B[i].T @ (at[i] - OFFSET[i]); hit = (i, q_[:2] / q_[2] / HALF[i], far, float(sc[i])); found_at = found_at or f["t"][k]
            m = td < 20; errs.append(np.median(np.abs(d - td)[m] / td[m]))
            cams.integrate(*points(d, op, oR, rng)); gt.integrate(*points(td, op, oR, rng))
            if not old or last is None or np.linalg.norm(op - last) > KEY_M: ch.add(rgb, d, op, oR); last = op
        yaw = f["rpy"][k][2]; h = np.array([np.cos(yaw), np.sin(yaw), 0]); heading = h if heading is None else heading * .93 + h * .07; heading /= np.linalg.norm(heading)
        E = -heading * 3.2 + [0, 0, 1.5]; L = heading * 3.0
        im, M = ch.draw(op + E, op + L); im = drone_overlay(Image.fromarray(im), M, op, oR)
        C = view_matrix(tp + E, tp + L, .75, 480, 360)[1]; rr, rz, rf = ref.shot(tp + E * .999, C, .75 * 1.0, gain=2.6); real = Image.fromarray(rr.copy())
        if j % 5 == 0: view.append(view_score(ch.z[1::2, 1::2], rz, rf))
        page = Image.new("RGB", (1600, 1000), (14, 16, 20)); dr = ImageDraw.Draw(page); page.paste(im, (20, 60))
        dr.text((20, 18), "카메라 8대로 만든 뒤 시점" + (" (정답 거리 사용)" if truth else ""), font=F1, fill="white"); dr.text((700, 22), f"비행 {f['t'][k]:.1f}초   거리 오차 {100 * errs[-1]:.0f}%", font=F2, fill=(170, 180, 195))
        dr.text((1000, 22), "카메라로 그린 동굴 지도 (위에서 봄)", font=F2, fill="white"); page.paste(top_map(cams, trail, op, 560), (1000, 60))
        for q in range(8):
            page.paste(Image.fromarray(rgb[q]).resize((118, 118)), (20 + 122 * q, 820)); dr.text((24 + 122 * q, 942), NAMES[q], font=F2, fill=(170, 180, 195))
        if hit is not None:
            i, uv, far, p_ = hit; cx, cy = 20 + 122 * i + (uv[0] + 1) * 59, 820 + (uv[1] + 1) * 59; w_ = float(np.clip(55 / far, 8, 40))
            dr.rectangle([max(cx - w_, 20 + 122 * i), max(cy - w_, 820), min(cx + w_, 137 + 122 * i), min(cy + w_, 937)], outline=(255, 210, 60), width=3)
            dr.text((420, 22), f"사람 {far:.1f} m ({100 * p_:.0f}%)", font=F2, fill=(255, 210, 60))
        dr.text((20, 790), "거리와 지도에 쓰는 입력은 이 카메라 8장 (" + ("위치도 카메라 + IMU + 거리 센서, LiDAR 없음" if "--vo" in sys.argv else "드론 위치만 LiDAR 추정값을 빌림") + ")", font=F2, fill="white"); dr.text((1000, 640), "비교용: 실제 동굴을 같은 자리에서 본 모습", font=F2, fill="white"); page.paste(real.resize((400, 300)), (1000, 670))
        out.append_data(np.asarray(page))
        if j in (len(ks) // 4, len(ks) // 2, 3 * len(ks) // 4): page.save(ROOT / f"out/{name}_{j}.png")
    out.close(); r = {"거리 오차 중앙(%)": 100 * float(np.median(errs)), **compare(cams, gt), **dict(zip(("화면 빈 픽셀(%)", "화면 거리 오차 중앙(%)", "화면 25% 넘게 틀림(%)", "끊긴 이웃(%)", "끊긴 이웃: 실제(%)"), np.nanmedian(view, 0).round(2).tolist()))}
    (ROOT / f"out/{name}.json").write_text(json.dumps(r, ensure_ascii=False, indent=1)); print(json.dumps(r, ensure_ascii=False))


if __name__ == "__main__":
    main()
