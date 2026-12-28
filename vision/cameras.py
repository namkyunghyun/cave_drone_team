"""드론 둘레의 카메라 8대: 옆 6대(60도 간격) + 위 + 아래. 빛은 드론에 달린 조명뿐이다.
동굴 모양(mesh.npz)과 실제 자세는 '렌즈에 무엇이 비치는지' 그리는 데만 쓴다. 드론 쪽에는 영상만 넘긴다."""
import sys
from pathlib import Path
import moderngl, numpy as np
from PIL import Image
ROOT = Path(__file__).resolve().parents[1]
SIZE, NEAR, FAR = 128, 0.05, 60.0
# 카메라 좌표: x 오른쪽, y 아래, z 앞. 열이 몸통 좌표(x 앞, y 왼쪽, z 위)에서 본 축이다.
def side(a): return np.array([[np.sin(a), 0, np.cos(a)], [-np.cos(a), 0, np.sin(a)], [0, -1, 0]], float)
NAMES = ["앞", "왼쪽 앞", "왼쪽 뒤", "뒤", "오른쪽 뒤", "오른쪽 앞", "위", "아래"]
UP = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float)         # 위를 보고, 영상 아래쪽이 앞
DOWN = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)
C2B = np.stack([side(k * np.pi / 3) for k in range(6)] + [UP, DOWN])
FOV = np.array([78.0] * 6 + [116.0] * 2)
HALF = np.tan(np.radians(FOV / 2))                                # 영상 끝의 기울기(가로=세로)
OFFSET = np.array([[0.12 * np.cos(k * np.pi / 3), 0.12 * np.sin(k * np.pi / 3), 0] for k in range(6)] + [[0, 0, 0.06], [0, 0, -0.06]])


def pixel_rays(n=SIZE):
    """(8, n, n, 3) 픽셀마다의 방향, 카메라 좌표, z=1."""
    u = (np.arange(n) + 0.5) / n * 2 - 1
    x, y = np.meshgrid(u, u)
    return np.stack([np.stack([x * h, y * h, np.ones_like(x)], -1) for h in HALF])


VS = """#version 330
uniform mat4 mvp; in vec3 pos; in vec3 nor; in vec3 col; out vec3 w; out vec3 n; out vec3 c;
void main(){ w=pos; n=nor; c=col; gl_Position=mvp*vec4(pos,1.0); }"""
FS = """#version 330
uniform vec3 eye; uniform vec3 fwd; uniform sampler2D wall; uniform sampler2D floor_; uniform int mode; uniform float gain;
in vec3 w; in vec3 n; in vec3 c; layout(location=0) out vec4 rgb; layout(location=1) out vec4 aux;
vec3 tri(sampler2D t, vec3 b, float s){ return texture(t,w.yz*s).rgb*b.x+texture(t,w.xz*s).rgb*b.y+texture(t,w.xy*s).rgb*b.z; }
void main(){
  vec3 g=normalize(cross(dFdx(w),dFdy(w))), N=normalize(n), L=eye-w; float d=length(L); L/=d;
  vec3 b=pow(abs(N),vec3(4.0)); b/=b.x+b.y+b.z;
  vec3 a=mix(tri(wall,b,.23)*.6+tri(wall,b,.041)*.4, tri(floor_,b,.31), smoothstep(.5,.8,abs(N.z))*step(dot(N,L)*0.+N.z,9.));
  if(mode==1) a=c;
  float lam=max(abs(dot(N,L))*.75+abs(dot(g,L))*.25,0.05);
  rgb=vec4(pow(clamp(a*lam*gain/(1.0+.09*d*d),0.,1.),vec3(1./2.2)),1.0);
  aux=vec4(dot(w-eye,fwd), dot(N,L), 1.0, 1.0); }"""


def vertex_normals(V, F):
    f = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    n = np.stack([np.bincount(F.ravel(), np.repeat(f[:, k], 3), len(V)) for k in range(3)], 1)
    return n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-9)


class Renderer:
    """삼각형 물체 하나(동굴)를 아무 시점에서나 그린다."""
    def __init__(self, size=(SIZE, SIZE), ctx=None):
        self.ctx = ctx or moderngl.create_standalone_context()
        self.ctx.enable(moderngl.DEPTH_TEST)
        self.prog = self.ctx.program(VS, FS); self.size = size
        self.fbo = self.ctx.framebuffer([self.ctx.texture(size, 4), self.ctx.texture(size, 4, dtype="f4")], self.ctx.depth_renderbuffer(size))
        for k, name in enumerate(("CaveWall", "Gravel")):
            im = Image.open(ROOT / f"maps/rescue_easy/textures/{name}_Albedo.jpg").convert("RGB").resize((1024, 1024))
            t = self.ctx.texture(im.size, 3, im.tobytes()); t.build_mipmaps(); t.use(k)
        self.prog["wall"], self.prog["floor_"] = 0, 1
        self.parts = []

    def add(self, V, F, color=None):
        data = np.hstack([V, vertex_normals(V, F), np.zeros_like(V) if color is None else np.broadcast_to(color, V.shape)]).astype("f4")
        vao = self.ctx.vertex_array(self.prog, [(self.ctx.buffer(data.tobytes()), "3f 3f 3f", "pos", "nor", "col")],
                                    self.ctx.buffer(F.astype("i4").tobytes()))
        self.parts.append((vao, color is not None))
        return self

    def shot(self, eye, C, half, gain=2.6, light=None):
        """C: 카메라 -> 세계 회전(열이 축). 영상 (h, w, 3), 앞 방향 거리(m, 안 보이면 inf), 앞면인지."""
        w, h = self.size; hx, hy = half * max(1, w / h), half * max(1, w / h) * h / w
        view = np.eye(4); view[:3, :3] = np.array([C[:, 0], -C[:, 1], -C[:, 2]]); view[:3, 3] = -view[:3, :3] @ eye
        P = np.array([[1 / hx, 0, 0, 0], [0, 1 / hy, 0, 0], [0, 0, -(FAR + NEAR) / (FAR - NEAR), -2 * FAR * NEAR / (FAR - NEAR)], [0, 0, -1, 0]])
        self.prog["mvp"].write((P @ view).T.astype("f4").tobytes())
        self.prog["eye"], self.prog["fwd"], self.prog["gain"] = tuple(eye), tuple(C[:, 2]), gain
        self.fbo.use(); self.fbo.clear(0, 0, 0, 0)
        for vao, colored in self.parts:
            self.prog["mode"] = int(colored); vao.render()
        rgb = np.frombuffer(self.fbo.read(components=3), "u1").reshape(h, w, 3)[::-1]
        aux = np.frombuffer(self.fbo.read(components=4, attachment=1, dtype="f4"), "f4").reshape(h, w, 4)[::-1]
        return rgb, np.where(aux[..., 2] > 0, aux[..., 0], np.inf), aux[..., 1]

    def rig(self, pos, R):
        """카메라 8대: (8, n, n, 3) uint8, (8, n, n) 거리, 앞면 비율."""
        out = [self.shot(pos + R @ o, R @ c, h) for o, c, h in zip(OFFSET, C2B, HALF)]
        dep = np.stack([o[1] for o in out]); f = np.stack([o[2] for o in out])
        return np.stack([o[0] for o in out]), dep, float((f[np.isfinite(dep)] > 0).mean()) if np.isfinite(dep).any() else 0.0


def cave(name):
    m = np.load(ROOT / "maps" / name / "mesh.npz")
    return Renderer().add(m["vertices"].astype(float), m["faces"])


if __name__ == "__main__":            # 사방이 빈틈없이 보이는지, 얼마나 빠른지 확인
    import time
    d = np.random.default_rng(0).normal(size=(200000, 3)); d /= np.linalg.norm(d, axis=1, keepdims=True)
    seen = np.zeros(len(d), int)
    for c, h in zip(C2B, HALF):
        q = d @ c; seen += (q[:, 2] > 0) & (np.abs(q[:, :2]) < h * q[:, 2:]).all(1)
    print("보이는 방향 %.2f%%, 두 대 이상 %.1f%%" % (100 * (seen > 0).mean(), 100 * (seen > 1).mean()))
    for name in sys.argv[1:] or ["small_2"]:
        import json
        r = cave(name); N = np.array(json.loads((ROOT / "maps" / name / "map.json").read_text())["graph"]["nodes"])
        ims = []
        for p in N[:: max(1, len(N) // 4)][:4]:
            t = time.perf_counter(); rgb, dep, front = r.rig(p[:3], np.eye(3)); ms = 1000 * (time.perf_counter() - t)
            print(name, p[:3].round(1), "%.1f ms, 앞면 %.2f, 거리 중앙 %.1f m, 허공 %.2f" % (ms, front, np.median(dep), np.isinf(dep).mean()))
            ims.append(np.hstack(rgb))
        Image.fromarray(np.vstack(ims)).save(ROOT / "out" / f"rig_{name}.png")
