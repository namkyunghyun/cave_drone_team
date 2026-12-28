"""깨지지 않는 뒤 시점: 여러 번 추정한 거리를 '표면까지의 거리' 칸(0.2 m)에 평균 내어 표면 하나를 만들고,
그 위에 최근 카메라 영상을 비춘다. 지금까지 찍은 것만 쓴다(앞날의 영상은 쓰지 않는다)."""
from collections import deque
import numpy as np, torch, torch.nn.functional as F
from skimage.measure import marching_cubes
from cameras import C2B, HALF, OFFSET, SIZE, vertex_normals
V, DIM, TR, KEYS, KEY_M, WMAX = 0.2, np.array([176, 176, 88]), 0.7, 10, 1.0, 2.0     # 칸(m), 칸 수(35 x 35 x 18 m), 자르는 거리, 영상 묶음
W_, H_ = 960, 720

VS = """#version 330
uniform mat4 mvp; in vec3 pos; in vec3 nor; out vec3 w; out vec3 n; out float z;
void main(){ w=pos; n=nor; gl_Position=mvp*vec4(pos,1.0); z=gl_Position.w; }"""
FS = """#version 330
#define K %d
uniform sampler2DArray img; uniform sampler2DArray dep; uniform vec3 eye; uniform int nk; uniform vec3 kp[K]; uniform mat3 kr[K];
uniform mat3 cb[8]; uniform vec3 co[8]; uniform float ch[8];
in vec3 w; in vec3 n; in float z; layout(location=0) out vec4 o; layout(location=1) out float oz;
void main(){
  vec3 N=normalize(n); if(dot(N,eye-w)<0.0) discard;             // 벽 너머에서 볼 때는 벽을 비워 속이 보이게
  vec3 s=vec3(0); float sw=0.0;
  for(int k=0;k<nk;k++){ vec3 b=(w-kp[k])*kr[k];
    for(int c=0;c<8;c++){ vec3 q=(b-co[c])*cb[c]; if(q.z<.1) continue; vec2 u=q.xy/q.z/ch[c]; float m=max(abs(u.x),abs(u.y)); if(m>.985) continue;
      vec2 t=(vec2(c%%4,c/4)+u*.5+.5)/vec2(4,2); float d=texture(dep,vec3(t,k)).r, e=(q.z-d)/(.12*d+.25);
      float L=length(q), a=max(dot(N,normalize(kp[k]-w)),.05);
      float g=exp(-e*e)*a*smoothstep(1.0,.8,m)/(.4+L*L); g=g*g*g*1e3+1e-12*step(q.z,d*1.6);
      s+=g*pow(texture(img,vec3(t,k)).rgb,vec3(2.2))*(1.0+.09*L*L); sw+=g; } }      // 멀수록 어두워진 만큼 되돌린다
  vec3 col=sw>0.0? s/sw*.42 : vec3(.07);
  col*=.45+.55*dot(N,normalize(eye-w)); oz=z;
  o=vec4(pow(clamp(mix(col,vec3(.004),smoothstep(8.,18.,z)),0.,1.),vec3(1./2.2)),1.0); }""" % KEYS


class Fusion:
    def __init__(self, ctx, view_matrix):
        self.ctx, self.vm = ctx, view_matrix; self.prog = ctx.program(VS, FS); self.dev = "mps"; self.vao = None; self.buf = []
        self.fbo = ctx.framebuffer([ctx.texture((W_, H_), 4), ctx.texture((W_, H_), 1, dtype="f4")], ctx.depth_renderbuffer((W_, H_)))
        self.T = torch.ones(*DIM, device=self.dev); self.W = torch.zeros(*DIM, device=self.dev); self.c0 = None
        ax = [torch.arange(int(n), device=self.dev, dtype=torch.float32) + .5 for n in DIM]
        self.idx = torch.stack(torch.meshgrid(*ax, indexing="ij"), -1)
        h = SIZE // 2; u = (np.arange(h) + .5) / h * 2 - 1; x, y = np.meshgrid(u, u)
        self.ln = torch.tensor(np.stack([np.sqrt(1 + (x * a) ** 2 + (y * a) ** 2) for a in HALF]), dtype=torch.float32, device=self.dev)
        self.keys = deque(maxlen=KEYS); self.slot = 0; self.last = None
        self.img = ctx.texture_array((4 * SIZE, 2 * SIZE, KEYS), 3); self.dep = ctx.texture_array((2 * SIZE, SIZE, KEYS), 1, dtype="f4")
        self.prog["cb"].write(C2B.transpose(0, 2, 1).astype("f4").tobytes()); self.prog["co"].write(OFFSET.astype("f4").tobytes()); self.prog["ch"].write(HALF.astype("f4").tobytes())

    def _move(self, pos):
        want = np.round(pos / V).astype(int) - DIM // 2
        if self.c0 is None: self.c0 = want
        s = want - self.c0
        if np.abs(s).max() < 8: return
        for A, v in ((self.T, 1.), (self.W, 0.)):
            B = torch.roll(A, tuple(int(-q) for q in s), (0, 1, 2))
            for a, q in enumerate(s):
                q = int(q); i = [slice(None)] * 3
                if q: i[a] = slice(-q, None) if q > 0 else slice(None, -q); B[tuple(i)] = v
            if v: self.T = B
            else: self.W = B
        self.c0 = want

    def add(self, rgb, dep, pos, R):
        self._move(pos); t = lambda a: torch.tensor(np.asarray(a), dtype=torch.float32, device=self.dev)
        d = t(dep); r = d * self.ln; big = F.max_pool2d(r[:, None], 3, 1, 1)[:, 0]; small = -F.max_pool2d(-r[:, None], 3, 1, 1)[:, 0]
        sure = (big / small < 1.35).float() * .95 + .05                  # 앞뒤 바위의 경계 픽셀은 거의 믿지 않는다
        p = (self.idx + t(self.c0)) * V - t(pos); body = p @ t(R); h = d.shape[-1]
        num, den = torch.zeros_like(self.T), torch.zeros_like(self.T)
        for c in range(8):
            q = (body - t(OFFSET[c])) @ t(C2B[c]); z = q[..., 2]; zz = z.clamp(min=.05); u = q[..., :2] / zz[..., None] / float(HALF[c])
            ok = (z > .1) & (u.abs().amax(-1) < 1); g = u.reshape(1, -1, 1, 2)
            s = 1 / F.grid_sample(1 / r[c][None, None], g, align_corners=False, padding_mode="border").reshape(z.shape)
            cf = F.grid_sample(sure[c][None, None], g, align_corners=False, padding_mode="border").reshape(z.shape)
            sdf = s - q.norm(dim=-1); ok &= (sdf > -TR) & (s < 25)
            w = ok * cf / (.5 + s) ** 2                                  # 먼 거리는 많이 틀리므로 조금만 믿는다
            num += (sdf / TR).clamp(-1, 1) * w; den += w
        self.T = torch.where(den > 0, (self.T * self.W + num) / (self.W + den).clamp(min=1e-9), self.T); self.W = (self.W + den).clamp(max=WMAX)
        self._mesh()
        # 영상 묶음: 1 m마다 새 칸, 그 사이에는 가장 최근 칸을 바꿔 쓴다
        if self.last is None or np.linalg.norm(pos - self.last) > KEY_M:
            self.last = pos; self.keys.append(None); self.slot = (self.slot + 1) % KEYS if self.slot_used() else self.slot
        self.keys[-1] = (self.slot, pos, R)
        a = np.vstack([np.hstack(rgb[:4]), np.hstack(rgb[4:])]); b = np.vstack([np.hstack(dep[:4]), np.hstack(dep[4:])]).astype("f4")
        self.img.write(np.ascontiguousarray(a).tobytes(), viewport=(0, 0, self.slot, 4 * SIZE, 2 * SIZE, 1))
        self.dep.write(np.ascontiguousarray(b).tobytes(), viewport=(0, 0, self.slot, 2 * SIZE, SIZE, 1))

    def slot_used(self): return any(k is not None for k in self.keys)

    def _mesh(self):
        k = torch.tensor([.25, .5, .25], device=self.dev); m = (self.W > 1e-4).float(); a, b = (self.T * m)[None, None], m[None, None]
        for s in ((3, 1, 1), (1, 3, 1), (1, 1, 3)) * 2:
            f = k.reshape(1, 1, *s); pad = tuple(x // 2 for x in s); a, b = F.conv3d(a, f, padding=pad), F.conv3d(b, f, padding=pad)
        T = (a / b.clamp(min=1e-6))[0, 0].cpu().numpy(); ok = m.bool().cpu().numpy()
        try: v, f, _, _ = marching_cubes(T, 0., mask=ok, allow_degenerate=False)
        except (ValueError, RuntimeError): return
        n = vertex_normals(v, f); i = np.clip(np.round(v + n * 1.5).astype(int), 0, DIM - 1); j = np.clip(np.round(v - n * 1.5).astype(int), 0, DIM - 1)
        if np.median(T[tuple(i.T)] - T[tuple(j.T)]) < 0: n = -n          # 빈 곳(+)을 보게
        for x in self.buf: x.release()
        vb = self.ctx.buffer(np.hstack([(v + .5 + self.c0) * V, n]).astype("f4").tobytes()); ib = self.ctx.buffer(f.astype("i4").tobytes())
        self.vao = self.ctx.vertex_array(self.prog, [(vb, "3f 3f", "pos", "nor")], ib); self.buf = [self.vao, vb, ib]

    def draw(self, eye, look, half=.75):
        M, _ = self.vm(eye, look, half, W_, H_); P = self.prog; self.fbo.use(); self.fbo.clear(.081, .081, .081)
        kp, kr = np.zeros((KEYS, 3), "f4"), np.zeros((KEYS, 3, 3), "f4")
        for s, p, R in self.keys: kp[s], kr[s] = p, R.T
        P["mvp"].write(M.T.astype("f4").tobytes()); P["eye"] = tuple(eye); P["nk"] = len(self.keys); P["kp"].write(kp.tobytes()); P["kr"].write(kr.tobytes())
        self.img.use(5); self.dep.use(6); P["img"], P["dep"] = 5, 6
        if self.vao: self.vao.render()
        self.z = np.frombuffer(self.fbo.read(components=1, attachment=1, dtype="f4"), "f4").reshape(H_, W_)[::-1]
        return np.frombuffer(self.fbo.read(components=3), "u1").reshape(H_, W_, 3)[::-1].copy(), M
