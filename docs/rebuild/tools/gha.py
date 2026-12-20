"""GitHub Actions에서 r32 검증을 나눠 돌린다.
    python gha.py run pilot|rest <몇 번째> <전체 몇 개>   비행하고 결과를 out/에 모은다
    python gha.py check <폴더>                          이미 아는 윈도우 결과와 같은지 본다(다르면 실패로 끝남)
    python gha.py report <폴더>                         결과 표"""
import gzip, json, os, shutil, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[3]; RUNS = ROOT / "runs/slam"; OUT = ROOT / "out"
PILOT = "r32=rescue_easy:12853 r32=rescue_easy:55221:20 r32=rescue_easy:40246:20 r32=rescue_easy:107:20 r32=rescue_easy:57274 r32=rescue_easy:0 r32=rescue_easy:4 r32=rescue_easy:91160:20 r32=rescue_easy:80513:20 r32=rescue_easy:65609".split()
REST = (ROOT / "docs/rebuild/tools/r32_left.txt").read_text().split()
# 기계마다 다른 것이 당연한 항목. 나머지는 모두 같아야 한다
SKIP = {"wall_s", "agent", "tag", "os", "python", "host", "cpu"}


def stem(item):
    m, s, *e = item.split("=")[1].split(":")
    return f"r32_{m}_s{s}" + (f"_e{e[0]}" if e else "")


def load(folder): return {p.stem: json.loads(p.read_text(encoding="utf-8")) for p in sorted(Path(folder).rglob("r32_*.json"))}


def run(which, i, n):
    items = {"pilot": PILOT, "rest": REST}[which][i::n]; OUT.mkdir(exist_ok=True)
    for it in items: (RUNS / f"{stem(it)}.json").unlink(missing_ok=True)      # 있으면 suite.py가 건너뛴다
    subprocess.run([sys.executable, "-X", "utf8", str(RUNS / "suite.py"), "gha", *items], cwd=ROOT, check=True)
    for it in items:
        f = RUNS / f"{stem(it)}.json"; err = f.with_suffix(".err")
        if not f.exists():                                                  # 프로그램이 멈춘 비행은 숨기지 않고 남긴다
            if err.exists(): shutil.copy(err, OUT)
            print("결과 없음:", it); continue
        r = json.loads(f.read_text(encoding="utf-8")); r["cpu"] = os.environ.get("CPU_NAME", "")
        r["agent_errors"] = err.read_text(errors="replace").count("agent error")
        (OUT / f.name).write_text(json.dumps(r), encoding="utf-8")
        if not r["success"] or r["worst_hit_ms"][0] >= 1.5:
            with gzip.open(OUT / f"{f.stem}.csv.gz", "wb") as g: g.write(f.with_suffix(".csv").read_bytes())


def check(folder):
    new, bad = load(folder), 0
    for it in PILOT:
        k = stem(it); a = json.loads((RUNS / f"{k}.json").read_text(encoding="utf-8")); b = new.get(k)
        diff = ["결과 없음"] if b is None else [f"{x}: {a[x]} -> {b.get(x)}" for x in a if x not in SKIP and a[x] != b.get(x)]
        bad += bool(diff); print(k, "같음" if not diff else "다름 | " + " | ".join(diff), "|", b and b["cpu"])
    print(f"시험 {len(PILOT)}개 중 {len(PILOT) - bad}개 같음"); return bad


def report(folder):
    R = load(folder); print(f"# r32 GitHub Actions 결과: {len(R)} / {len(REST)}개\n")
    print("| 비행 | 성공 | 랩 타임 (s) | 가장 센 충돌 (m/s) | 에이전트 오류 | 비고 |\n|---|---|---|---|---|---|")
    for k, r in sorted(R.items(), key=lambda x: (x[1]["success"], -x[1]["worst_hit_ms"][0])):
        print(f"| {k[4:]} | {'O' if r['success'] else '**X**'} | {r['lap_time_s']} | {r['worst_hit_ms'][0]} | {r['agent_errors']} | {r['crash_cause'] or ''} |")
    for it in REST:
        if stem(it) not in R: print(f"| {stem(it)[4:]} | 결과 없음 | | | | |")


if __name__ == "__main__":
    c, *a = sys.argv[1:]
    if c == "run": run(a[0], int(a[1]), int(a[2]))
    elif c == "check": sys.exit(1 if check(a[0]) else 0)
    else: report(a[0])
