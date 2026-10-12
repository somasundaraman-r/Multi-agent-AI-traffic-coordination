"""
Independent DQN traffic-signal control for the existing SUMO grid project.

Usage from the project root:
  python -m pip install torch
  python src/learning/train_dqn.py --mode train --episodes 30
  python src/learning/train_dqn.py --mode evaluate --checkpoint outputs/dqn/checkpoint.pt --seed 7

This controller is intentionally separate from the historical V3 scripts.
It uses SUMO's existing signal programs and only requests transitions to
existing green phases; SUMO remains responsible for programmed yellow phases.
"""
from __future__ import annotations

import argparse
import json
import os
import random
import sys
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

try:
    import sumo
    import traci
except ImportError as exc:
    raise SystemExit(
        "SUMO's Python tools are unavailable. Activate the project's venv and "
        "verify SUMO_HOME/PYTHONPATH before running this script."
    ) from exc

try:
    import torch
    from torch import nn
    import torch.optim as optim
except ImportError as exc:
    raise SystemExit(
        "PyTorch is required for DQN. Install it in this project's venv with: "
        "python -m pip install torch"
    ) from exc


ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs" / "simulation.sumocfg"
DEFAULT_OUTPUT = ROOT / "outputs" / "dqn"
DEVICE = torch.device("cuda" if torch.cuda.is_available() else "cpu")


@dataclass
class Transition:
    state: np.ndarray
    action: int
    reward: float
    next_state: np.ndarray
    done: bool


class ReplayBuffer:
    def __init__(self, capacity: int = 20_000) -> None:
        self.items: deque[Transition] = deque(maxlen=capacity)

    def add(self, item: Transition) -> None:
        self.items.append(item)

    def sample(self, size: int) -> list[Transition]:
        return random.sample(self.items, size)

    def __len__(self) -> int:
        return len(self.items)


class QNetwork(nn.Module):
    def __init__(self, input_dim: int, output_dim: int) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(input_dim, 128),
            nn.ReLU(),
            nn.Linear(128, 128),
            nn.ReLU(),
            nn.Linear(128, output_dim),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.net(x)


class DQNAgent:
    def __init__(self, state_dim: int, action_dim: int, lr: float) -> None:
        self.state_dim = state_dim
        self.action_dim = action_dim
        self.policy = QNetwork(state_dim, action_dim).to(DEVICE)
        self.target = QNetwork(state_dim, action_dim).to(DEVICE)
        self.target.load_state_dict(self.policy.state_dict())
        self.target.eval()
        self.optimizer = optim.Adam(self.policy.parameters(), lr=lr)
        self.memory = ReplayBuffer()
        self.steps = 0

    def act(self, state: np.ndarray, epsilon: float) -> int:
        if random.random() < epsilon:
            return random.randrange(self.action_dim)
        with torch.no_grad():
            x = torch.as_tensor(state, dtype=torch.float32, device=DEVICE).unsqueeze(0)
            return int(self.policy(x).argmax(dim=1).item())

    def learn(self, batch_size: int, gamma: float) -> float | None:
        if len(self.memory) < batch_size:
            return None
        batch = self.memory.sample(batch_size)
        states = torch.as_tensor(np.stack([x.state for x in batch]), dtype=torch.float32, device=DEVICE)
        actions = torch.as_tensor([x.action for x in batch], dtype=torch.int64, device=DEVICE).unsqueeze(1)
        rewards = torch.as_tensor([x.reward for x in batch], dtype=torch.float32, device=DEVICE)
        next_states = torch.as_tensor(np.stack([x.next_state for x in batch]), dtype=torch.float32, device=DEVICE)
        dones = torch.as_tensor([x.done for x in batch], dtype=torch.float32, device=DEVICE)

        current_q = self.policy(states).gather(1, actions).squeeze(1)
        with torch.no_grad():
            next_q = self.target(next_states).max(dim=1).values
            target_q = rewards + gamma * next_q * (1.0 - dones)

        loss = nn.functional.smooth_l1_loss(current_q, target_q)
        self.optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(self.policy.parameters(), 5.0)
        self.optimizer.step()
        self.steps += 1
        if self.steps % 250 == 0:
            self.target.load_state_dict(self.policy.state_dict())
        return float(loss.item())


class SignalAgent:
    """Per-intersection feature/action mapping for one SUMO traffic light."""

    def __init__(self, tls_id: str) -> None:
        self.tls_id = tls_id
        active_program = traci.trafficlight.getProgram(tls_id)
        logic = next(
            (x for x in traci.trafficlight.getAllProgramLogics(tls_id)
             if x.programID == active_program),
            None,
        )
        if logic is None:
            raise RuntimeError(f"No active traffic-light program for {tls_id}")
        self.logic = logic
        self.links = traci.trafficlight.getControlledLinks(tls_id)
        self.phases = list(logic.phases)
        self.green_phases: list[int] = []
        self.phase_movements: dict[int, list[tuple[str, str]]] = {}
        for phase_idx, phase in enumerate(self.phases):
            # Yellow-clearance phases are transitions, not agent actions.
            # Some contain a G for a movement that remains green.
            if "y" in phase.state.lower():
                continue
            if not any(ch in "Gg" for ch in phase.state):
                continue
            movements: set[tuple[str, str]] = set()
            for signal_idx, signal in enumerate(phase.state):
                if signal not in "Gg" or signal_idx >= len(self.links):
                    continue
                for connection in self.links[signal_idx]:
                    if len(connection) >= 2:
                        movements.add((connection[0], connection[1]))
            if movements:
                self.green_phases.append(phase_idx)
                self.phase_movements[phase_idx] = sorted(movements)
        if len(self.green_phases) < 2:
            raise RuntimeError(
                f"{tls_id} has only {len(self.green_phases)} usable green phases; "
                "DQN requires at least two."
            )
        self.phase_to_action = {p: i for i, p in enumerate(self.green_phases)}
        self.action_to_phase = list(self.green_phases)
        self.incoming_lanes = sorted({
            incoming for movements in self.phase_movements.values()
            for incoming, _ in movements
        })
        self.state_dim = 2 * len(self.green_phases) + 1

    def observe(self, green_age: int) -> np.ndarray:
        # Per candidate phase: normalized stopped demand and downstream queue.
        features: list[float] = []
        for phase_idx in self.green_phases:
            movements = self.phase_movements[phase_idx]
            demand = 0
            downstream_queue = 0
            seen_downstream: set[str] = set()
            for incoming, outgoing in movements:
                outgoing_edge = traci.lane.getEdgeID(outgoing)
                for veh_id in traci.lane.getLastStepVehicleIDs(incoming):
                    try:
                        if traci.vehicle.getSpeed(veh_id) < 0.1:
                            route = traci.vehicle.getRoute(veh_id)
                            route_idx = traci.vehicle.getRouteIndex(veh_id)
                            if route_idx + 1 < len(route) and route[route_idx + 1] == outgoing_edge:
                                demand += 1
                    except traci.TraCIException:
                        continue
                if outgoing not in seen_downstream:
                    seen_downstream.add(outgoing)
                    downstream_queue += traci.lane.getLastStepHaltingNumber(outgoing)
            features.append(min(demand / 20.0, 2.0))
            features.append(min(downstream_queue / 30.0, 2.0))
        features.append(min(green_age / 60.0, 2.0))
        return np.asarray(features, dtype=np.float32)

    def current_action(self) -> int | None:
        phase = traci.trafficlight.getPhase(self.tls_id)
        return self.phase_to_action.get(phase)


def make_sumo_command(seed: int, tripinfo: Path, log: Path, gui: bool = False) -> list[str]:
    binary_dir = Path(sumo.SUMO_HOME) / "bin"
    binary = binary_dir / ("sumo-gui.exe" if gui else "sumo.exe")
    if not binary.exists():
        binary = binary_dir / ("sumo-gui" if gui else "sumo")
    if not binary.exists():
        raise FileNotFoundError(f"SUMO executable not found under {binary_dir}")
    if not CONFIG.exists():
        raise FileNotFoundError(f"SUMO config not found: {CONFIG}")
    return [
        str(binary), "-c", str(CONFIG), "--seed", str(seed),
        "--tripinfo-output", str(tripinfo), "--no-step-log", "true",
        "--duration-log.disable", "true", "--log", str(log),
    ]


def start_simulation(seed: int, out_dir: Path, gui: bool = False) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    tripinfo = out_dir / "tripinfo.xml"
    log = out_dir / "sumo.log"
    traci.start(make_sumo_command(seed, tripinfo, log, gui=gui))


def extract_metrics(out_dir: Path, queue_samples: list[float], episode: int, seed: int) -> dict[str, Any]:
    tripinfo = out_dir / "tripinfo.xml"
    if not tripinfo.exists():
        raise FileNotFoundError(f"SUMO did not create {tripinfo}")
    trips = ET.parse(tripinfo).getroot().findall("tripinfo")
    durations = [float(t.get("duration", 0)) for t in trips]
    waiting = [float(t.get("waitingTime", 0)) for t in trips]
    losses = [float(t.get("timeLoss", 0)) for t in trips]
    expected = 500
    log_text = (out_dir / "sumo.log").read_text(encoding="utf-8", errors="replace") if (out_dir / "sumo.log").exists() else ""
    return {
        "controller": "Independent DQN",
        "episode": episode,
        "seed": seed,
        "vehicles_arrived": len(trips),
        "expected_vehicles": expected,
        "completion_rate": round(len(trips) / expected, 4),
        "mean_trip_duration_s": round(float(np.mean(durations)), 3) if durations else None,
        "mean_waiting_time_s": round(float(np.mean(waiting)), 3) if waiting else None,
        "mean_time_loss_s": round(float(np.mean(losses)), 3) if losses else None,
        "mean_sampled_queue_length": round(float(np.mean(queue_samples)), 3) if queue_samples else None,
        "teleport_warning_count": sum("Teleporting vehicle" in line for line in log_text.splitlines()),
    }


def write_json(path: Path, obj: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, indent=2), encoding="utf-8")


def save_checkpoint(path: Path, agents: dict[str, DQNAgent], metadata: dict[str, Any]) -> None:
    payload = {
        "metadata": metadata,
        "agents": {
            tls_id: {
                "state_dim": agent.state_dim,
                "action_dim": agent.action_dim,
                "policy": agent.policy.state_dict(),
            }
            for tls_id, agent in agents.items()
        },
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(payload, path)


def load_checkpoint(path: Path, signals: dict[str, SignalAgent], lr: float) -> tuple[dict[str, DQNAgent], dict[str, Any]]:
    payload = torch.load(path, map_location=DEVICE, weights_only=False)
    agents: dict[str, DQNAgent] = {}
    for tls_id, spec in payload["agents"].items():
        if tls_id not in signals:
            raise RuntimeError(f"Checkpoint traffic light {tls_id} not present in network")
        signal = signals[tls_id]
        if spec["state_dim"] != signal.state_dim or spec["action_dim"] != len(signal.action_to_phase):
            raise RuntimeError(f"Network/action schema changed for traffic light {tls_id}")
        agent = DQNAgent(spec["state_dim"], spec["action_dim"], lr)
        agent.policy.load_state_dict(spec["policy"])
        agent.target.load_state_dict(spec["policy"])
        agents[tls_id] = agent
    return agents, payload.get("metadata", {})


def run_episode(
    episode: int,
    seed: int,
    out_dir: Path,
    agents: dict[str, DQNAgent],
    signals: dict[str, SignalAgent],
    train: bool,
    epsilon: float,
    decision_interval: int,
    min_green: int,
    batch_size: int,
    gamma: float,
    gui: bool = False,
) -> dict[str, Any]:
    start_simulation(seed, out_dir, gui=gui)
    tls_ids = sorted(signals)
    steps = 0
    departed: set[str] = set()
    queue_samples: list[float] = []
    green_started = {tls: 0 for tls in tls_ids}
    last_phase = {tls: traci.trafficlight.getPhase(tls) for tls in tls_ids}
    pending_target: dict[str, int | None] = {tls: None for tls in tls_ids}
    # One outstanding transition per signal. It remains open while SUMO is
    # executing yellow/all-red and while the minimum-green constraint applies.
    previous: dict[str, tuple[np.ndarray, int, float] | None] = {tls: None for tls in tls_ids}
    losses: list[float] = []
    episode_reward = {tls: 0.0 for tls in tls_ids}
    accumulated_reward = {tls: 0.0 for tls in tls_ids}
    try:
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            steps += 1
            departed.update(traci.simulation.getDepartedIDList())

            for tls in tls_ids:
                phase = traci.trafficlight.getPhase(tls)
                target = pending_target[tls]
                signal = signals[tls]
                if target is not None and phase == target:
                    pending_target[tls] = None
                    green_started[tls] = steps
                elif phase != last_phase[tls] and phase in signal.phase_to_action:
                    # Also track green phases reached by SUMO's programmed cycle,
                    # not only phases explicitly requested by the agent.
                    green_started[tls] = steps
                last_phase[tls] = phase

            # Global congestion reward, shared by agents; negative queue encourages throughput.
            incoming_lanes = sorted({lane for s in signals.values() for lane in s.incoming_lanes})
            total_queue = float(sum(traci.lane.getLastStepHaltingNumber(lane) for lane in incoming_lanes))
            step_reward = -total_queue / max(len(incoming_lanes), 1)
            for tls in tls_ids:
                accumulated_reward[tls] += step_reward
                episode_reward[tls] += step_reward

            if steps % decision_interval != 0:
                continue

            for tls in tls_ids:
                signal = signals[tls]
                current_phase = traci.trafficlight.getPhase(tls)
                current_action = signal.phase_to_action.get(current_phase)
                green_age = steps - green_started[tls]
                state = signal.observe(green_age)

                # Do not close or replace a transition while the action is still
                # being executed, SUMO is in yellow/all-red, or minimum green has
                # not elapsed. This prevents the same transition being inserted
                # repeatedly with fragmented rewards.
                if (
                    pending_target[tls] is not None
                    or current_action is None
                    or green_age < min_green
                ):
                    continue

                # Close the previous action exactly once, at the next valid
                # decision point, after its accumulated reward has been observed.
                prior = previous[tls]
                if train and prior is not None:
                    old_state, old_action, _ = prior
                    agents[tls].memory.add(
                        Transition(
                            old_state,
                            old_action,
                            accumulated_reward[tls],
                            state,
                            False,
                        )
                    )
                    loss = agents[tls].learn(batch_size, gamma)
                    if loss is not None:
                        losses.append(loss)
                accumulated_reward[tls] = 0.0

                action = agents[tls].act(state, epsilon if train else 0.0)

                # Safety guard: prevent indefinite green-phase starvation.
                # If the green has lasted 40 seconds, force the other action
                # when the policy still requests the current phase.
                max_green = 40
                if green_age >= max_green and action == current_action:
                    action = (current_action + 1) % len(signal.action_to_phase)

                target_phase = signal.action_to_phase[action]
                if target_phase != current_phase:
                    pending_target[tls] = target_phase
                    # End the current green early; SUMO runs its programmed
                    # yellow clearance before reaching the next green.
                    traci.trafficlight.setPhaseDuration(tls, 0.1)
                else:
                    # Keep the selected green active until the next decision.
                    traci.trafficlight.setPhaseDuration(
                        tls, max(decision_interval + 1, 2)
                    )
                previous[tls] = (state.copy(), action, 0.0)

            queue_samples.append(total_queue)

        # Mark the most recent experience terminal.
        if train:
            for tls in tls_ids:
                if previous[tls] is not None:
                    state, action, _ = previous[tls]
                    agents[tls].memory.add(Transition(state, action, accumulated_reward[tls], state, True))
                    loss = agents[tls].learn(batch_size, gamma)
                    if loss is not None:
                        losses.append(loss)
    finally:
        if traci.isLoaded():
            traci.close()

    metrics = extract_metrics(out_dir, queue_samples, episode, seed)
    metrics["simulation_steps"] = steps
    metrics["departed_vehicles"] = len(departed)
    metrics["mean_training_loss"] = round(float(np.mean(losses)), 6) if losses else None
    metrics["episode_reward_mean"] = round(float(np.mean(list(episode_reward.values()))), 3)
    write_json(out_dir / "metrics.json", metrics)
    return metrics


def initialize_signals(seed: int, scratch: Path) -> dict[str, SignalAgent]:
    start_simulation(seed, scratch)
    try:
        tls_ids = sorted(traci.trafficlight.getIDList())
        signals = {tls: SignalAgent(tls) for tls in tls_ids}
    finally:
        if traci.isLoaded():
            traci.close()
    if not signals:
        raise RuntimeError("No traffic lights found in the configured SUMO network.")
    return signals


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("train", "evaluate"), default="train")
    parser.add_argument("--episodes", type=int, default=30)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--decision-interval", type=int, default=5)
    parser.add_argument("--min-green", type=int, default=10)
    parser.add_argument("--batch-size", type=int, default=64)
    parser.add_argument("--gamma", type=float, default=0.95)
    parser.add_argument("--learning-rate", type=float, default=0.001)
    parser.add_argument("--epsilon-start", type=float, default=1.0)
    parser.add_argument("--epsilon-end", type=float, default=0.05)
    parser.add_argument("--epsilon-decay-episodes", type=int, default=25)
    parser.add_argument("--checkpoint", type=Path, default=DEFAULT_OUTPUT / "checkpoint.pt")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()

    if args.episodes < 1 or args.decision_interval < 1 or args.min_green < 0:
        parser.error("episodes/decision interval must be positive and min-green nonnegative")
    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)

    # Bootstrap signal schemas from the actual network before training.
    schema_dir = args.output / "_schema_probe"
    signals = initialize_signals(args.seed, schema_dir)
    if schema_dir.exists():
        # Probe outputs are disposable; only remove our own probe directory.
        import shutil
        shutil.rmtree(schema_dir, ignore_errors=True)

    if args.mode == "evaluate":
        if not args.checkpoint.exists():
            raise SystemExit(f"Checkpoint not found: {args.checkpoint}")

        agents, metadata = load_checkpoint(args.checkpoint, signals, args.learning_rate)
        missing = set(signals) - set(agents)
        if missing:
            raise RuntimeError(f"Checkpoint missing traffic-light agents: {sorted(missing)}")

        results = []
        evaluation_root = args.output / "evaluation"

        for episode_index in range(args.episodes):
            eval_seed = args.seed + episode_index
            out_dir = evaluation_root / f"seed_{eval_seed}"

            metrics = run_episode(
                episode=episode_index,
                seed=eval_seed,
                out_dir=out_dir,
                agents=agents,
                signals=signals,
                train=False,
                epsilon=0.0,
                decision_interval=args.decision_interval,
                min_green=args.min_green,
                batch_size=args.batch_size,
                gamma=args.gamma,
                gui=args.gui,
            )
            metrics["checkpoint"] = str(args.checkpoint)
            metrics["training_metadata"] = metadata
            write_json(out_dir / "metrics.json", metrics)
            results.append(metrics)

            print(
                f"Evaluation {episode_index + 1:03d}/{args.episodes} | "
                f"seed={eval_seed} | "
                f"arrived={metrics['vehicles_arrived']}/{metrics['expected_vehicles']} | "
                f"wait={metrics['mean_waiting_time_s']}s | "
                f"trip={metrics['mean_trip_duration_s']}s | "
                f"queue={metrics['mean_sampled_queue_length']} | "
                f"teleports={metrics['teleport_warning_count']}"
            )

        aggregate_fields = (
            "completion_rate",
            "mean_trip_duration_s",
            "mean_waiting_time_s",
            "mean_time_loss_s",
            "mean_sampled_queue_length",
            "teleport_warning_count",
        )
        aggregate = {}
        for field in aggregate_fields:
            values = [
                float(item[field])
                for item in results
                if item.get(field) is not None
            ]
            if values:
                aggregate[field] = {
                    "mean": round(float(np.mean(values)), 3),
                    "std_population": round(float(np.std(values)), 3),
                    "n": len(values),
                }

        summary = {
            "controller": "Independent DQN",
            "checkpoint": str(args.checkpoint),
            "episodes_requested": args.episodes,
            "seeds": [item["seed"] for item in results],
            "results": results,
            "aggregate": aggregate,
        }
        summary_path = evaluation_root / "summary.json"
        write_json(summary_path, summary)

        print("\\n=== EVALUATION SUMMARY ===")
        print(json.dumps(aggregate, indent=2))
        print(f"Per-seed metrics: {evaluation_root / 'seed_<seed>' / 'metrics.json'}")
        print(f"Summary saved: {summary_path}")
        return

    agents = {
        tls: DQNAgent(signal.state_dim, len(signal.action_to_phase), args.learning_rate)
        for tls, signal in signals.items()
    }
    history: list[dict[str, Any]] = []
    for episode in range(1, args.episodes + 1):
        # Use deterministic but distinct seeds per episode.
        episode_seed = args.seed + episode - 1
        fraction = min((episode - 1) / max(args.epsilon_decay_episodes - 1, 1), 1.0)
        epsilon = args.epsilon_start + fraction * (args.epsilon_end - args.epsilon_start)
        out_dir = args.output / "training" / f"episode_{episode:03d}"
        metrics = run_episode(
            episode=episode, seed=episode_seed, out_dir=out_dir, agents=agents, signals=signals,
            train=True, epsilon=epsilon, decision_interval=args.decision_interval,
            min_green=args.min_green, batch_size=args.batch_size, gamma=args.gamma, gui=args.gui,
        )
        metrics["epsilon"] = round(epsilon, 4)
        history.append(metrics)
        print(
            f"Episode {episode:03d}/{args.episodes} | seed={episode_seed} | "
            f"arrived={metrics['vehicles_arrived']}/{metrics['expected_vehicles']} | "
            f"wait={metrics['mean_waiting_time_s']}s | trip={metrics['mean_trip_duration_s']}s | "
            f"queue={metrics['mean_sampled_queue_length']} | epsilon={epsilon:.3f}"
        )
        save_checkpoint(args.checkpoint, agents, {
            "episodes_trained": episode,
            "base_seed": args.seed,
            "decision_interval": args.decision_interval,
            "min_green": args.min_green,
            "state_schema": {tls: signals[tls].state_dim for tls in signals},
            "action_schema": {tls: signals[tls].action_to_phase for tls in signals},
        })
        write_json(args.output / "training_history.json", history)

    print(f"\nCheckpoint saved: {args.checkpoint}")
    print(f"Training history saved: {args.output / 'training_history.json'}")
    print("Training is complete only after checking convergence and evaluating held-out seeds.")


if __name__ == "__main__":
    main()
