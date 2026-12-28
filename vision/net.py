"""카메라 8대 영상 -> 카메라마다 거리 + 드론 둘레 3차원 칸(빈 곳/바위). 입력은 영상뿐이다."""
import numpy as np, torch, torch.nn as nn, torch.nn.functional as F
from cameras import C2B, HALF, OFFSET, SIZE, pixel_rays
GRID, CELL = (32, 32, 16), 0.5                                  # 16 x 16 x 8 m, 드론이 가운데
DMIN, DMAX = 0.2, 40.0


def voxel_points():
    ax = [(np.arange(n) + 0.5 - n / 2) * CELL for n in GRID]
    return np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)


def project(points):
    """몸통 좌표 점이 카메라마다 어디에 찍히나: 위치 (8, N, 2) [-1, 1], 앞 방향 거리 (8, N), 보이는지 (8, N)."""
    q = np.stack([(points - o) @ c for o, c in zip(OFFSET, C2B)])
    z = q[..., 2]; uv = q[..., :2] / np.maximum(z, 1e-3)[..., None] / HALF[:, None, None]
    return uv, z, (z > 0.1) & (np.abs(uv) < 1).all(-1)


def block(i, o, s=1):
    return nn.Sequential(nn.Conv2d(i, o, 3, s, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU(), nn.Conv2d(o, o, 3, 1, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU())


class Net(nn.Module):
    def __init__(self, w=32):
        super().__init__()
        rays = pixel_rays()
        self.register_buffer("rays", torch.tensor(rays[..., :2], dtype=torch.float32).permute(0, 3, 1, 2))
        self.e1, self.e2, self.e3, self.e4, self.e5 = block(5, w, 2), block(w, 2 * w, 2), block(2 * w, 4 * w, 2), block(4 * w, 6 * w, 2), block(6 * w, 8 * w, 2)
        self.mix = nn.TransformerEncoderLayer(8 * w, 4, 16 * w, 0.0, batch_first=True, norm_first=True)   # 카메라끼리 정보 교환
        self.pos = nn.Parameter(torch.randn(1, 8 * 16, 8 * w) * 0.02)
        self.d4, self.d3, self.d2, self.d1 = block(14 * w, 4 * w), block(8 * w, 3 * w), block(5 * w, 2 * w), block(3 * w, w)
        self.depth = nn.Conv2d(w, 1, 1)
        uv, z, ok = project(voxel_points())
        self.register_buffer("uv", torch.tensor(uv, dtype=torch.float32)[:, :, None]); self.register_buffer("ok", torch.tensor(ok, dtype=torch.float32))
        self.register_buffer("vz", torch.tensor(np.log(np.maximum(z, .1)), dtype=torch.float32))
        c = 24
        self.lift = nn.Conv2d(2 * w, c, 1)
        conv = lambda i, o, s=1: nn.Sequential(nn.Conv3d(i, o, 3, s, 1, bias=False), nn.BatchNorm3d(o), nn.ReLU())
        self.v1, self.v2, self.v3 = conv(c + 2, 32), nn.Sequential(conv(32, 64, 2), conv(64, 64)), conv(96, 32)
        self.occ = nn.Conv3d(32, 1, 1)

    def forward(self, img):                                      # (B, 8, 3, n, n), 0~1
        B = len(img); x = img.reshape(B * 8, 3, SIZE, SIZE)
        a = self.e1(torch.cat([x * 2 - 1, self.rays.repeat(B, 1, 1, 1)], 1)); b = self.e2(a); c = self.e3(b); d = self.e4(c); e = self.e5(d)
        t = self.mix(e.flatten(2).transpose(1, 2).reshape(B, 8 * 16, -1) + self.pos)
        e = e + t.reshape(B * 8, 16, -1).transpose(1, 2).reshape(e.shape)
        up = lambda y, s: torch.cat([F.interpolate(y, scale_factor=2, mode="nearest"), s], 1)
        d = self.d4(up(e, d)); c = self.d3(up(d, c)); b = self.d2(up(c, b)); a = self.d1(up(b, a))
        logd = self.depth(a).reshape(B, 8, SIZE // 2, SIZE // 2) + 1.0
        # 칸마다 자기가 찍히는 픽셀의 특징과, 그 픽셀의 거리와 자기 거리의 차이를 모은다
        n = self.uv.shape[1]; grid = self.uv.repeat(B, 1, 1, 1)
        f = F.grid_sample(self.lift(b), grid, align_corners=False).reshape(B, 8, -1, n)
        g = F.grid_sample(logd.detach().reshape(B * 8, 1, SIZE // 2, SIZE // 2), grid, align_corners=False).reshape(B, 8, 1, n) - self.vz[None, :, None]
        m = self.ok[None, :, None]; s = m.sum(1).clamp(min=1)
        v = torch.cat([(f * m).sum(1) / s, (g.clamp(-2, 2) * m).sum(1) / s, self.ok.amax(0).expand(B, 1, n)], 1).reshape(B, -1, *GRID)
        v1 = self.v1(v); v2 = F.interpolate(self.v2(v1), scale_factor=2, mode="nearest")
        return logd, self.occ(self.v3(torch.cat([v1, v2], 1))).reshape(B, n)


def occupancy_label(depth):
    """정답 칸: 0 빈 곳, 1 바위 겉면, -1 안 보임(채점에서 뺌). depth: (8, h, h) 앞 방향 거리."""
    uv, z, ok = project(voxel_points()); h = depth.shape[-1]
    px = np.clip(((uv + 1) / 2 * h).astype(int), 0, h - 1)
    d = np.stack([depth[k][px[k, :, 1], px[k, :, 0]] for k in range(8)])
    rock = (ok & (np.abs(z - d) <= 0.6 * CELL)).any(0); free = (ok & (z < d - 0.6 * CELL)).any(0)
    return np.where(rock, 1, np.where(free, 0, -1)).astype(np.int8)
