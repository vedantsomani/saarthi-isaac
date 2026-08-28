"""Safely measure Phase 8 Isaac Lab vector-environment capacity.

The supervisor is Kit-free. Every candidate runs in a fresh child process so
CUDA/PhysX OOM cannot poison the next trial. Results are intentionally written
under ignored ``logs/``; this script never produces a training checkpoint.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys
import time
from typing import Callable

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))


def nvidia_smi_mib() -> float | None:
    try:
        result = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10, check=False)
        return float(result.stdout.strip().splitlines()[0]) if result.returncode == 0 and result.stdout.strip() else None
    except (OSError, ValueError, subprocess.SubprocessError):
        return None


def is_oom(text: str) -> bool:
    lowered = text.lower()
    return any(token in lowered for token in ("out of memory", "cuda error: out of memory", "cuda out of memory", "physx out of memory", "failed to allocate cuda", "cuda allocation"))


def parse_child_result(output: str) -> dict[str, object] | None:
    for line in reversed(output.splitlines()):
        try:
            value = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(value, dict) and value.get("phase8_child") is True:
            return value
    return None


def capacity_sequence(minimum: int, maximum: int) -> tuple[int, ...]:
    if type(minimum) is not int or type(maximum) is not int or minimum < 1 or maximum < minimum:
        raise ValueError("capacity bounds must be positive ordered integers")
    values: list[int] = []
    current = minimum
    while current <= maximum:
        values.append(current)
        current *= 2
    return tuple(values)


def select_capacity(
    candidates: tuple[int, ...], cap_mib: int, runner: Callable[[int], dict[str, object]],
) -> tuple[int | None, list[dict[str, object]]]:
    """Return last safe count; OOM/cap stop, other child failures raise."""
    safe: int | None = None
    attempts: list[dict[str, object]] = []
    for count in candidates:
        result = runner(count); attempts.append(result)
        status = result.get("status")
        if status == "oom": break
        if status != "ok": raise RuntimeError(f"non-OOM benchmark child failure at {count}: {result.get('detail', '')}")
        vram = result.get("vram_mib")
        if not isinstance(vram, (int, float)): raise RuntimeError("child did not report authoritative nvidia-smi VRAM")
        if vram >= cap_mib: break
        safe = count
    return safe, attempts


def run_child(
    count: int,
    steps: int,
    config_path: str,
    *,
    warmup_steps: int = 8,
    timeout_s: float = 600.0,
    log_directory: Path | None = None,
) -> dict[str, object]:
    """Run one Kit candidate with file-backed output and external VRAM polling."""

    if type(count) is not int or count < 1 or type(steps) is not int or steps < 1:
        raise ValueError("count and steps must be positive integers")
    if type(warmup_steps) is not int or warmup_steps < 0 or not 1 <= timeout_s <= 3600:
        raise ValueError("warmup_steps or timeout_s is out of bounds")
    output_directory = log_directory or (ROOT / "logs" / "rl_env_benchmark")
    output_directory.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%dT%H%M%S_%f")
    stdout_path = output_directory / f"candidate_{count}_{stamp}.stdout.log"
    stderr_path = output_directory / f"candidate_{count}_{stamp}.stderr.log"
    command = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--child",
        "--num-envs",
        str(count),
        "--steps",
        str(steps),
        "--warmup-steps",
        str(warmup_steps),
        "--config",
        str(Path(config_path).resolve()),
    ]
    baseline = nvidia_smi_mib()
    peak = baseline
    started = time.monotonic()
    timed_out = False
    with stdout_path.open("w", encoding="utf-8") as stdout_stream, stderr_path.open(
        "w", encoding="utf-8"
    ) as stderr_stream:
        process = subprocess.Popen(command, cwd=ROOT, stdout=stdout_stream, stderr=stderr_stream, text=True)
        while process.poll() is None:
            sample = nvidia_smi_mib()
            if sample is not None:
                peak = max(sample, peak if peak is not None else sample)
            if time.monotonic() - started > timeout_s:
                timed_out = True
                process.terminate()
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=10)
                break
            time.sleep(0.25)
    stdout = stdout_path.read_text(encoding="utf-8", errors="replace")
    stderr = stderr_path.read_text(encoding="utf-8", errors="replace")
    payload = parse_child_result(stdout)
    paths = {"stdout_log": str(stdout_path), "stderr_log": str(stderr_path)}
    if timed_out:
        return {
            "phase8_child": True,
            "num_envs": count,
            "status": "error",
            "exit_code": process.returncode,
            "detail": f"benchmark child exceeded {timeout_s:.1f} s",
            "vram_mib": peak,
            "vram_baseline_mib": baseline,
            **paths,
        }
    if process.returncode == 0 and payload is not None:
        child_vram = payload.get("vram_mib")
        if isinstance(child_vram, (int, float)):
            peak = max(float(child_vram), peak if peak is not None else float(child_vram))
        payload["status"] = "ok"
        payload["exit_code"] = process.returncode
        payload["child_reported_vram_mib"] = child_vram
        payload["vram_mib"] = peak
        payload["vram_baseline_mib"] = baseline
        payload.update(paths)
        return payload
    detail = (stdout + "\n" + stderr)[-8000:]
    return {"phase8_child": True, "num_envs": count, "status": "oom" if is_oom(detail) else "error", "exit_code": process.returncode, "detail": detail, "vram_mib": peak, "vram_baseline_mib": baseline, **paths}


def child_main(num_envs: int, steps: int, warmup_steps: int, config_path: str) -> int:
    # AppLauncher must precede all Kit-heavy imports, including our adapter.
    from isaaclab.app import AppLauncher
    print("PHASE8_CHILD app_launcher_start", flush=True)
    launcher = AppLauncher(headless=True)
    app = launcher.app
    env = None
    try:
        print("PHASE8_CHILD app_launcher_ready", flush=True)
        import torch
        from saarthi.rl.config import load_rl_environment_config
        from saarthi.rl.isaac_env import LightweightNavigationEnv, make_isaac_env_cfg
        source = load_rl_environment_config(config_path)
        cfg = make_isaac_env_cfg(source, num_envs=num_envs); cfg.debug_vis = False
        env = LightweightNavigationEnv(cfg)
        print("PHASE8_CHILD environment_created", flush=True)
        env.reset()
        print("PHASE8_CHILD reset_complete", flush=True)
        hover_action = torch.zeros(num_envs, 3, device=env.device)
        for _ in range(warmup_steps): env.step(hover_action)
        if torch.cuda.is_available(): torch.cuda.synchronize()
        print("PHASE8_CHILD warmup_complete", flush=True)
        initial_position = env.root_positions_w
        action = torch.zeros(num_envs, 3, device=env.device)
        action[:, 0] = 0.25
        outputs_finite = True
        start = time.perf_counter()
        for _ in range(steps):
            observation, reward, _, _, _ = env.step(action)
            outputs_finite = outputs_finite and bool(
                torch.isfinite(observation["policy"]).all()
                and torch.isfinite(reward).all()
                and torch.isfinite(env.root_positions_w).all()
                and torch.isfinite(env.last_controller_thrust_n).all()
            )
        if torch.cuda.is_available(): torch.cuda.synchronize()
        elapsed = time.perf_counter() - start
        final_position = env.root_positions_w
        displacement = final_position - initial_position
        mean_motion_m = torch.linalg.vector_norm(displacement, dim=-1).mean().item()
        mean_displacement_enu_m = displacement.mean(dim=0).detach().cpu().tolist()
        mean_thrust_n = env.last_controller_thrust_n.mean().item()
        if not outputs_finite:
            raise RuntimeError("physical benchmark produced a non-finite state, observation, reward, or wrench")
        if mean_motion_m <= 1.0e-6:
            raise RuntimeError("physical benchmark did not respond to its bounded local-goal action")
        print(json.dumps({"phase8_child": True, "num_envs": num_envs, "seed": source.seed, "steps": steps, "warmup_steps": warmup_steps, "elapsed_s": elapsed, "effective_env_steps": num_envs * steps, "vector_steps_per_s": num_envs * steps / elapsed, "vram_mib": nvidia_smi_mib(), "device": str(env.device), "robot_mass_kg": env.robot_mass_kg, "outputs_finite": outputs_finite, "mean_motion_m": mean_motion_m, "mean_displacement_enu_m": mean_displacement_enu_m, "mean_controller_thrust_n": mean_thrust_n, "torch_version": torch.__version__}), flush=True)
        return 0
    finally:
        if env is not None:
            env.close()
        app.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=str(ROOT / "configs" / "rl" / "lightweight_env.yaml"))
    parser.add_argument("--steps", type=int, default=120)
    parser.add_argument("--warmup-steps", type=int, default=8)
    parser.add_argument("--timeout-s", type=float, default=600.0)
    parser.add_argument("--child", action="store_true")
    parser.add_argument("--num-envs", type=int)
    parser.add_argument("--smoke", action="store_true", help="run one isolated configured-minimum Kit child")
    args = parser.parse_args()
    if args.steps < 1 or args.warmup_steps < 0 or not 1 <= args.timeout_s <= 3600:
        raise SystemExit("invalid steps, warmup, or timeout")
    if args.child:
        if args.num_envs is None or args.num_envs < 1: raise SystemExit("--child requires positive --num-envs")
        return child_main(args.num_envs, args.steps, args.warmup_steps, args.config)
    from saarthi.reproducibility import hash_config
    from saarthi.rl.config import load_rl_environment_config
    cfg = load_rl_environment_config(args.config)
    candidates = (cfg.benchmark_min_envs,) if args.smoke else capacity_sequence(cfg.benchmark_min_envs, cfg.benchmark_max_envs)
    out_dir = ROOT / "logs" / "rl_env_benchmark"; out_dir.mkdir(parents=True, exist_ok=True)
    safe, attempts = select_capacity(candidates, cfg.max_vram_mib, lambda count: run_child(count, args.steps, args.config, warmup_steps=args.warmup_steps, timeout_s=args.timeout_s, log_directory=out_dir))
    report = {"generated_utc": datetime.now(timezone.utc).isoformat(), "config": str(Path(args.config).resolve()), "config_hash": hash_config(asdict(cfg)), "vram_cap_mib": cfg.max_vram_mib, "last_safe_num_envs": safe, "attempts": attempts}
    path = out_dir / f"capacity_{datetime.now().strftime('%Y%m%dT%H%M%S')}.json"; path.write_text(json.dumps(report, indent=2, sort_keys=True), encoding="utf-8")
    print(json.dumps(report, indent=2, sort_keys=True))
    if safe is None: return 2
    return 0


if __name__ == "__main__": raise SystemExit(main())
