"""Finite scheduling models. Native worker and coupling regressions run in CTest."""

from itertools import permutations


def cancellation_conflicts(*, atomic: bool) -> list[tuple[str, ...]]:
    """Enumerate competing critical sections, including the former split busy check."""
    actions = ("publish", "cancel") if atomic else ("read_busy", "publish", "cancel")
    conflicts = []
    for schedule in permutations(actions):
        if not atomic and schedule.index("cancel") < schedule.index("read_busy"):
            continue
        busy = True
        observed_busy = cancelled = published = False
        for event in schedule:
            if event == "read_busy":
                observed_busy = busy
            elif event == "cancel":
                cancelled = busy if atomic else observed_busy
            else:
                published = not cancelled
                busy = False
        if cancelled and published:
            conflicts.append(schedule)
    return conflicts


def test_only_one_of_publication_and_cancellation_can_win():
    assert cancellation_conflicts(atomic=False) == [("read_busy", "publish", "cancel")]
    assert cancellation_conflicts(atomic=True) == []


def test_supersession_and_independent_cfd_mailbox():
    """Flight completion must neither revive stale pressure nor replace its identity."""
    initial = ("project", "revision", 1)
    for changed in (("other", "revision", 1), ("project", "next", 1), ("project", "revision", 2)):
        # CFD starts first. A separate flight can finish only after CFD exits.
        for events in permutations(("cfd_exit", "switch", "flight_exit", "consume")):
            if events.index("flight_exit") < events.index("cfd_exit"):
                continue
            active = initial
            pending = consumed = latest = None
            for event in events:
                if event == "switch":
                    active = changed
                    pending = None
                elif event == "cfd_exit" and active == initial:
                    pending = latest = ("pressure", initial)
                elif event == "flight_exit":
                    latest = ("flight", active)
                elif event == "consume":
                    consumed, pending = pending, None
            # Independent oracle based on the event order, not the mailbox predicate.
            available = events.index("cfd_exit") < events.index("consume") < events.index("switch")
            assert consumed == (("pressure", initial) if available else None), events
            assert latest[0] == "flight"
