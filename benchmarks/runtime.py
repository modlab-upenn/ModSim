"""ASV CPU benchmarks; native simulator jobs use the dedicated local harness."""

from __future__ import annotations

from typing import ClassVar

from ._workloads import Workload, make_workload


class RuntimeScaling:
    """Measure independent size dimensions without GUI or native-engine startup."""

    params: ClassVar = [
        ["event-window", "event-count", "metrics", "assemblies", "state", "protocol"],
        [100, 1000, 10000],
    ]
    param_names: ClassVar = ["workload", "size"]
    timeout = 120

    def setup(self, name: str, size: int) -> None:
        self.fixture: Workload = make_workload(name, size)
        self.fixture.validate(self.fixture.operation())

    def time_operation(self, name: str, size: int) -> None:
        self.fixture.operation()

    def peakmem_operation(self, name: str, size: int) -> object:
        return self.fixture.operation()

    def teardown(self, name: str, size: int) -> None:
        self.fixture.close()


class RoutingScaling(RuntimeScaling):
    """Track path lookup and clearance with independently named dimensions."""

    params: ClassVar = [["reservation", "routing-sweep", "routing-blocked"], [10, 100, 1000]]
