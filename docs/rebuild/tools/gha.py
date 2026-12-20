"""GitHub Actions에서 r32 검증을 나눠 돌린다.
    python gha.py run <몇 번째> <전체 몇 개>   서버가 기존 결과를 재현하는지 보고, 같을 때만 남은 비행을 맡는다
    python gha.py report <폴더>                결과 표"""
import gzip, json, os, shutil, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[3]; RUNS = ROOT / "runs/slam"; OUT = ROOT / "out"
PROBE = ["r32=rescue_easy:91160:20", "r32=rescue_easy:40246:20"]
REST = (ROOT / "docs/rebuild/tools/r32_left.txt").read_text().split()
# 기계마다 다른 것이 당연한 항목. 나머지는 모두 같아야 한다
SKIP = {"wall_s", "agent", "tag", "os", "python", "host", "cpu"}


def stem(item):
    m, s, *e = item.split("=")[1].split(":")
    return f"r32_{m}_s{s}" + (f"_e{e[0]}" if e else "")


def load(folder): return {p.stem: json.loads(p.read_text(encoding="utf-8")) for p in sorted(Path(folder).rglob("r32_*.json"))}


def fly(items):
    for it in items: (RUNS / f"{stem(it)}.json").unlink(missing_ok=True)      # 있으면 suite.py가 건너뛴다
    subprocess.run([sys.executable, "-X", "utf8", str(RUNS / "suite.py"), "gha", *items], cwd=ROOT, check=True)


def same_machine(i):
    """이 서버가 기존 윈도우 결과를 그대로 다시 만드는가. CPU에 민감했던 두 비행으로 본다."""
    old = {it: json.loads((RUNS / f"{stem(it)}.json").read_text(encoding="utf-8")) for it in PROBE}; fly(PROBE); ok, rec = True, {}
    for it in PROBE:
        f = RUNS / f"{stem(it)}.json"; new = json.loads(f.read_text(encoding="utf-8")) if f.exists() else {}
        diff = [x for x in old[it] if x not in SKIP and old[it][x] != new.get(x)]; ok &= not diff
        rec[it] = {"같음": not diff, "성공": new.get("success"), "랩": [old[it]["lap_time_s"], new.get("lap_time_s")], "충돌": [old[it]["worst_hit_ms"], new.get("worst_hit_ms")]}
    (OUT / f"probe_{os.environ['ROUND']}_{i}.json").write_text(json.dumps({"cpu": os.environ.get("CPU_NAME", "").strip(), "통과": ok, "비행": rec}, ensure_ascii=False), encoding="utf-8")
    print("기존 윈도우와", "같음" if ok else "다름: 이 서버는 쓰지 않는다", rec); return ok


def run(i, n):
    done = load(RUNS / "actions/rest"); items = [it for it in REST if stem(it) not in done]; items = items[i::n] or items[i % len(items):][:1] if items else []; OUT.mkdir(exist_ok=True)
    print("맡은 비행", len(items))
    if not items or not same_machine(i): return
    fly(items)
    for it in items:
        f = RUNS / f"{stem(it)}.json"; err = f.with_suffix(".err")
        if not f.exists():                                                  # 프로그램이 멈춘 비행은 숨기지 않고 남긴다
            if err.exists(): shutil.copy(err, OUT)
            print("결과 없음:", it); continue
        r = json.loads(f.read_text(encoding="utf-8")); r["cpu"] = os.environ.get("CPU_NAME", "").strip()
        r["agent_errors"] = err.read_text(errors="replace").count("agent error")
        (OUT / f.name).write_text(json.dumps(r), encoding="utf-8")
        if not r["success"] or r["worst_hit_ms"][0] >= 1.5:
            with gzip.open(OUT / f"{f.stem}.csv.gz", "wb") as g: g.write(f.with_suffix(".csv").read_bytes())


def report(folder):
    R = load(folder); print(f"# r32 GitHub Actions 결과: {len(R)} / {len(REST)}개\n")
    print("| 비행 | 성공 | 랩 타임 (s) | 가장 센 충돌 (m/s) | 에이전트 오류 | 비고 |\n|---|---|---|---|---|---|")
    for k, r in sorted(R.items(), key=lambda x: (x[1]["success"], -x[1]["worst_hit_ms"][0])):
        print(f"| {k[4:]} | {'O' if r['success'] else '**X**'} | {r['lap_time_s']} | {r['worst_hit_ms'][0]} | {r['agent_errors']} | {r['crash_cause'] or ''} |")
    P = [json.loads(p.read_text(encoding="utf-8")) for p in sorted(Path(folder).glob("probe_*.json"))]
    for c in sorted({p["cpu"] for p in P}): print(f"\n서버 {c}: 기존과 같음 {sum(p['통과'] for p in P if p['cpu'] == c)} / {sum(p['cpu'] == c for p in P)}대")
    print("\n못 돌린 비행:", " ".join(stem(it)[4:] for it in REST if stem(it) not in R) or "없음")


if __name__ == "__main__":
    if sys.argv[1] == "run": run(int(sys.argv[2]), int(sys.argv[3]))
    else: report(sys.argv[2])
