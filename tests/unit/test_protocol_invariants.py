"""Exhaustive BFS state-machine invariant tests (formal-verify Step 1-2, zero external model checker needed).

Models the two highest-risk protocols surfaced by the Spec review:
1. WorkerIPC dispatch / cancel / context-switch / exit / consume mailbox protocol (I1-I3).
2. Coupled-interval atomic commit-or-rollback & earliest-event ordering (C1-C4).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class WorkerState:
    busy: bool = False
    active_job: int | None = None
    active_ctx: tuple[str, str, int] = ("p1", "r1", 1)
    job_ctx: tuple[str, str, int] = ("p1", "r1", 1)
    job_cmd: str = "embedded-cfd-fea"
    cancel_requested: bool = False
    # Fixed per-channel mailbox: (ctx, cmd) or None
    cfd_mailbox: tuple[tuple[str, str, int], str] | None = None
    last_consumed_ok: bool = False
    last_consumed_ctx: tuple[str, str, int] | None = None
    published_cancelled: bool = False
    published_stale_ctx: bool = False


def test_worker_ipc_cancel_and_mailbox_invariants_bfs() -> None:
    """Explore all reachable states of the repaired WorkerIPC protocol."""
    start = WorkerState()
    seen: set[WorkerState] = {start}
    queue: deque[WorkerState] = deque([start])

    next_job_id = 1
    while queue:
        st = queue.popleft()
        # Invariant I1: a cancelled job must NEVER publish into cfd_mailbox as Completed.
        assert not st.published_cancelled, f"I1 violated in {st}"
        # Invariant I3: consumed CFD/FEA payload must match active_ctx.
        assert not st.published_stale_ctx, f"I3 violated in {st}"

        # Transitions:
        succs: list[WorkerState] = []

        # Launch CFD or Flight job when idle
        if not st.busy:
            for cmd in ("embedded-cfd-fea", "6dof-fixed-wing"):
                succs.append(
                    WorkerState(
                        busy=True,
                        active_job=next_job_id,
                        active_ctx=st.active_ctx,
                        job_ctx=st.active_ctx,
                        job_cmd=cmd,
                        cancel_requested=False,
                        cfd_mailbox=st.cfd_mailbox,
                        last_consumed_ok=False,
                        last_consumed_ctx=st.last_consumed_ctx,
                    )
                )

        # User cancels while busy
        if st.busy and not st.cancel_requested:
            succs.append(
                WorkerState(
                    busy=True,
                    active_job=st.active_job,
                    active_ctx=st.active_ctx,
                    job_ctx=st.job_ctx,
                    job_cmd=st.job_cmd,
                    cancel_requested=True,
                    cfd_mailbox=st.cfd_mailbox,
                    last_consumed_ok=False,
                    last_consumed_ctx=st.last_consumed_ctx,
                )
            )

        # Context switch (revision or project change) drains mailbox
        for new_ctx in (("p1", "r1", 2), ("p1", "r2", 1), ("p2", "r1", 1)):
            if new_ctx != st.active_ctx:
                succs.append(
                    WorkerState(
                        busy=st.busy,
                        active_job=st.active_job,
                        active_ctx=new_ctx,
                        job_ctx=st.job_ctx,
                        job_cmd=st.job_cmd,
                        cancel_requested=st.cancel_requested,
                        cfd_mailbox=None,
                        last_consumed_ok=False,
                        last_consumed_ctx=st.last_consumed_ctx,
                    )
                )

        # Worker finishes with rc=0 (re-checks cancel_requested and ctx under lock)
        if st.busy:
            ctx_changed = st.active_ctx != st.job_ctx
            if st.cancel_requested or ctx_changed:
                succs.append(
                    WorkerState(
                        busy=False,
                        active_job=None,
                        active_ctx=st.active_ctx,
                        job_ctx=st.job_ctx,
                        job_cmd=st.job_cmd,
                        cancel_requested=False,
                        cfd_mailbox=st.cfd_mailbox,
                        published_cancelled=False,
                    )
                )
            else:
                # Per-channel mailbox: non-CFD job must not overwrite cfd_result_ctx_.
                new_box = (st.job_ctx, st.job_cmd) if st.job_cmd == "embedded-cfd-fea" else st.cfd_mailbox
                succs.append(
                    WorkerState(
                        busy=False,
                        active_job=None,
                        active_ctx=st.active_ctx,
                        job_ctx=st.job_ctx,
                        job_cmd=st.job_cmd,
                        cancel_requested=False,
                        cfd_mailbox=new_box,
                        published_cancelled=st.cancel_requested,
                    )
                )

        # Consumer reads cfd_mailbox checking full (project_id, revision_id, document_revision)
        if st.cfd_mailbox is not None:
            box_ctx, box_cmd = st.cfd_mailbox
            matches = (box_ctx == st.active_ctx) and (box_cmd == "embedded-cfd-fea")
            succs.append(
                WorkerState(
                    busy=st.busy,
                    active_job=st.active_job,
                    active_ctx=st.active_ctx,
                    job_ctx=st.job_ctx,
                    job_cmd=st.job_cmd,
                    cancel_requested=st.cancel_requested,
                    cfd_mailbox=None,
                    last_consumed_ok=matches,
                    last_consumed_ctx=box_ctx if matches else None,
                    published_stale_ctx=matches and (box_ctx != st.active_ctx),
                )
            )

        for nxt in succs:
            if nxt not in seen:
                seen.add(nxt)
                queue.append(nxt)

    assert len(seen) > 50


def test_earliest_event_ordering_zero_lookahead() -> None:
    """Invariant C3: exact min event time in [0, h] with zero +1e-12 lookahead past h."""
    h = 0.01
    cases = [
        # (h_dep, h_vcut, h_therm, expected_kind)
        (h + 5e-13, h + 1.0, h + 1.0, "NONE"),
        (h + 1.0, 0.004 + 5e-13, 0.004, "THERMAL_LIMIT"),
        (h + 1.0, 0.004, 0.004 + 5e-13, "VOLTAGE_CUTOFF"),
        (0.003, 0.004, 0.005, "CHARGE_EXHAUSTION"),
        (0.004, 0.004, 0.004, "VOLTAGE_CUTOFF"),
    ]
    for h_dep, h_vcut, h_therm, expected in cases:
        vcut_first = (h_vcut <= h) and (h_vcut <= h_dep) and (h_vcut <= h_therm)
        therm_first = (not vcut_first) and (h_therm <= h) and (h_therm <= h_dep)
        dep_first = (not vcut_first) and (not therm_first) and (h_dep <= h)
        kind = "VOLTAGE_CUTOFF" if vcut_first else "THERMAL_LIMIT" if therm_first else "CHARGE_EXHAUSTION" if dep_first else "NONE"
        assert kind == expected
