"""Isolated, loopback-only ROS experiments. Each run owns its processes."""
import argparse, concurrent.futures, csv, math, os, signal, socket, subprocess, time, xmlrpc.client, zipfile
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[2] / "IA-Tracker"
EXE = ROOT / "devel/lib"
HERE = Path(__file__).resolve().parent


def port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return str(sock.getsockname()[1])


def launch(work, engine, method, case, repeat, seconds=0, *, variant=None, slot_id=None, configure=None, map_seed=None):
    label = f"{engine}_{case}_{variant or method}_{repeat}"
    path = work / label
    path.mkdir()
    if map_seed is not None:
        seed = int(map_seed)
        lines = (work / f"{seed}.target").read_text().splitlines()
    else:
        seed = 2027 if case == "main" else 2664
        with zipfile.ZipFile(ROOT / "experiments/2026-12-18/traces.zip") as z:
            lines = z.read(("recorded" if case == "main" else case) + ".txt").decode().splitlines()
    if seconds:
        lines = lines[: round(20 * seconds)]
    (path / "target.txt").write_text("\n".join(lines) + "\n")
    master = port()
    gzport = port()
    while master == gzport:
        gzport = port()
    env = dict(
        os.environ,
        ROS_MASTER_URI="http://127.0.0.1:" + master,
        ROS_IP="127.0.0.1",
        ROS_HOSTNAME="127.0.0.1",
        ROS_HOME=str(path / "ros"),
        ROS_LOG_DIR=str(path / "log"),
        HOME=str(path),
        GAZEBO_IP="127.0.0.1",
        GAZEBO_MASTER_URI="http://127.0.0.1:" + gzport,
        GAZEBO_MODEL_DATABASE_URI="",
        GAZEBO_PLUGIN_PATH=str(work),
        IA_TIMES=str(path / "ms.csv"),
        IA_DIR=str(path),
        OMP_NUM_THREADS="2",
        OPENCV_FOR_THREADS_NUM="2",
        OPENBLAS_NUM_THREADS="1",
    )
    procs = []
    # Peer trials receive disjoint pairs of physical cores and their two SMT siblings.
    # Rotate allocation across repetitions. Applies to child processes only.
    pinned = []
    if (
        engine == "gz"
        and repeat.isdigit()
        and hasattr(os, "sched_getaffinity")
        and os.sched_getaffinity(0) == set(range(16))
    ):
        base = ["initial", "paper", "e7", "paperstop"].index(method) if slot_id is None else slot_id
        slot = (base + int(repeat) - 1) % 4
        cores = [slot * 2 + i for i in [0, 1, 8, 9]]
        pinned = ["taskset", "-c", ",".join(map(str, cores))]
        (path / "cores.txt").write_text(pinned[-1])

    def start(name, *args):
        with (path / (name + ".log")).open("w") as log:
            p = subprocess.Popen(
                pinned + list(args),
                env=env,
                cwd=path,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            procs.append((name, p))
        return p

    try:
        start("master", "roscore", "-p", master)
        remote = xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"])
        for _ in range(120):
            try:
                if remote.getPid("/trial")[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(0.1)
        else:
            raise RuntimeError("master failed")
        config = work / ("initial" if method == "initial" else "current") / "configs"

        def load(name):
            return yaml.safe_load((config / (name + ".yaml")).read_text())

        planner = load("tracking")
        predictor = load("prediction")
        if method.startswith("paper"):
            planner.update(
                exp_bound=True,
                exp_known=True,
                exp_multi=True,
                exp_stop=method == "paperstop",
                exp_strong=True,
                exp_stats=str(path / "planning.csv"),
            )
            planner["lbfgs"]["iters"] = 100
            predictor["tau"] = 0.6
        if configure:
            configure(variant, planner, predictor)
        simulator = yaml.safe_load((ROOT / "src/simulator/configs/simulator.yaml").read_text())
        simulator["map"]["seed"] = seed
        simulator["target"]["radius"] = 0.25
        simulator["tracker"].update(width=0.4, length=1.0)
        simulator.update(replay_file=str(path / "target.txt"), trace_file=str(path / "trace.csv"))
        params = {
            "mapping": load("mapping"),
            "planning": planner,
            "prediction": predictor,
            "simulator": simulator,
            "use_sim_time": engine == "gz",
        }
        (path / "settings.yaml").write_text(yaml.safe_dump(params))
        for key, val in params.items():
            assert remote.setParam("/trial", "/" + key, val)[0] == 1
        start("mapping", EXE / "ia_tracker/mapping")
        start("prediction", EXE / "ia_tracker/prediction")
        start(
            "tracking",
            work
            / ("initial-build" if method == "initial" else "current-build")
            / "devel/lib/ia_tracker/tracking",
            "__name:=tracking",
            "_corner_mode:=" + ("E" if method == "e7" else "A"),
        )
        for _ in range(150):
            pubs, subs, _ = remote.getSystemState("/trial")[2]
            if "/cmd_vel" in dict(pubs) and "/bezier" in dict(subs) and "/scan" in dict(subs):
                break
            time.sleep(0.1)
        else:
            raise RuntimeError(label + " ROS nodes not ready")
        print("start", label, len(lines), flush=True)
        if engine == "native":
            sim = start("engine", EXE / "simulator/simulator")
        else:
            sim = start("engine", "gzserver", "--verbose", work / (str(seed) + ".world"))
        begin = time.monotonic()
        while time.monotonic() - begin < 60 + len(lines) / 12:
            if (path / "complete").exists() and engine == "gz":
                break
            if sim.poll() is not None:
                if engine == "native" and sim.returncode == 0:
                    break
                raise RuntimeError(label + " engine failed")
            for k, p in procs[:-1]:
                if p.poll() is not None:
                    raise RuntimeError(label + " " + k + " died")
            time.sleep(0.2)
        else:
            raise RuntimeError(label + " timeout")
        wall = time.monotonic() - begin
        (path / "elapsed.txt").write_text(str(wall))
    finally:
        for sig in [signal.SIGINT, signal.SIGTERM, signal.SIGKILL]:
            for _, p in reversed(procs):
                if p.poll() is None:
                    try:
                        os.killpg(p.pid, sig)
                    except ProcessLookupError:
                        pass
            for _ in range(30):
                if all(p.poll() is not None for _, p in procs):
                    break
                time.sleep(0.1)
    t = list(csv.DictReader((path / "trace.csv").open()))
    assert len(t) == len(lines) and any(abs(float(r["v"])) > 0.00001 for r in t), label
    for r, l in zip(t, lines):
        x, y, yaw = map(float, l.split())
        assert math.hypot(float(r["qx"]) - x, float(r["qy"]) - y) < 1e-6
        assert abs(math.remainder(float(r["qyaw"]) - yaw, 2 * math.pi)) < 1e-6
    print(
        "done",
        label,
        len(t),
        sum(int(r["lost"]) for r in t) / 20,
        "s lost",
        round(wall, 1),
        "s wall",
        flush=True,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("work", type=Path)
    p.add_argument("engine", choices=["native", "gz"])
    p.add_argument("case", choices=["main", "right", "straight"])
    p.add_argument("repeat")
    p.add_argument("methods", nargs="+", choices=["initial", "paper", "e7", "paperstop"])
    p.add_argument("--seconds", type=float, default=0)
    a = p.parse_args()
    jobs = [(a.case, a.repeat)]
    if a.repeat == "batch":
        assert a.engine == "gz" and a.case == "main" and not a.seconds
        jobs = [("main", str(i)) for i in (1, 2, 3)] + [("right", "1"), ("straight", "1")]
    for case, rep in jobs:
        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
            tasks = [
                pool.submit(launch, a.work, a.engine, m, case, rep, a.seconds) for m in a.methods
            ]
            for result in tasks:
                result.result()
