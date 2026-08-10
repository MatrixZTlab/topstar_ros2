"""Deterministic pallet-stacking pattern generator (Part 3, week 1).

Pure geometry: box dims + pallet dims -> per-box target pose, neighbor
class, approach direction. No ROS2 / Isaac Sim dependency, so this module
is unit-testable in isolation (see test_palletize_pattern.py) and can be
imported by both the sim wireframe visualizer and, eventually, the real
`place_box` action server. See docs/PALLETIZING_PROJECT_PLAN.md, week 1:
"box dims + pallet dims -> per-box target pose, neighbor mask, approach
direction. Unit-test full-pallet layouts."

Deliberately "simple" per week 1 scope: one footprint, one fixed yaw for
every box, no per-layer brick alternation (interlocking is a later
iteration once the seating policy is trained on this baseline).
"""
from __future__ import annotations

import dataclasses
import enum
import math


class NeighborClass(enum.Enum):
    """Which already-placed lateral neighbor(s) a cell has at its own
    placement time.

    Boxes are filled in a fixed raster order (row-major: the -x row before
    the +x row, the -y column before the +y column within a row), so at
    placement time a cell can only ever have its -x and/or -y neighbor
    already filled -- never +x or +y (those come later). That collapses to
    exactly four modes, matching the seating policy's conditioning input
    (see PALLETIZING_PROJECT_PLAN.md: "four discrete modes total").
    """

    NONE = "none"
    X = "x"
    Y = "y"
    CORNER = "corner"


@dataclasses.dataclass(frozen=True)
class BoxSpec:
    """Box outer dimensions, in the frame the box sits in on the pallet."""

    size_x: float
    size_y: float
    size_z: float

    def __post_init__(self) -> None:
        if self.size_x <= 0 or self.size_y <= 0 or self.size_z <= 0:
            raise ValueError(f"Box dimensions must be positive, got {self}")


@dataclasses.dataclass(frozen=True)
class PalletSpec:
    """Usable footprint of the pallet, in world frame.

    (origin_x, origin_y, size_x, size_y) is the MEASURED pallet footprint
    -- keep these as the physical measurement (e.g. what a chassis-vs-
    pallet-edge collision keepout should be computed against), not a
    packing-tuned value. `yaw_deg` rotates the whole grid about the
    (origin_x, origin_y) corner (about world z), for pallets that are not
    world-axis-aligned. `gap` is the clearance deliberately left between
    adjacent boxes (0 = flush).

    `margin_x0`/`margin_x1`/`margin_y0`/`margin_y1` (added 2026-07-23,
    default 0 = old behavior unchanged) inset the PACKING area from each
    edge of the measured footprint independently, without touching the
    measurement itself: `margin_x0` pulls the row=0 side back from the
    `origin_x` edge, `margin_x1` pulls the last row back from the
    `origin_x + size_x` edge, and `margin_y0`/`margin_y1` do the same for
    columns against the `origin_y`/`origin_y + size_y` edges. Useful when
    the measured footprint has some slop and the grid, placed flush
    against it, visibly overhangs a real edge -- tune these instead of
    the measurement so the "physical pallet" and "packing area" stay
    distinct, reusable numbers.
    """

    origin_x: float
    origin_y: float
    top_z: float
    size_x: float
    size_y: float
    yaw_deg: float = 0.0
    gap: float = 0.0
    margin_x0: float = 0.0
    margin_x1: float = 0.0
    margin_y0: float = 0.0
    margin_y1: float = 0.0

    def __post_init__(self) -> None:
        for name in ("margin_x0", "margin_x1", "margin_y0", "margin_y1"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be >= 0, got {getattr(self, name)}")
        if self.size_x - self.margin_x0 - self.margin_x1 <= 0:
            raise ValueError(
                f"margin_x0 ({self.margin_x0}) + margin_x1 ({self.margin_x1}) "
                f"leaves no usable footprint out of size_x={self.size_x}"
            )
        if self.size_y - self.margin_y0 - self.margin_y1 <= 0:
            raise ValueError(
                f"margin_y0 ({self.margin_y0}) + margin_y1 ({self.margin_y1}) "
                f"leaves no usable footprint out of size_y={self.size_y}"
            )
        if self.size_x <= 0 or self.size_y <= 0:
            raise ValueError(f"Pallet footprint must be positive, got {self}")
        if self.gap < 0:
            raise ValueError(f"gap must be >= 0, got {self.gap}")

    @property
    def usable_origin_x(self) -> float:
        return self.origin_x + self.margin_x0

    @property
    def usable_origin_y(self) -> float:
        return self.origin_y + self.margin_y0

    @property
    def usable_size_x(self) -> float:
        return self.size_x - self.margin_x0 - self.margin_x1

    @property
    def usable_size_y(self) -> float:
        return self.size_y - self.margin_y0 - self.margin_y1


@dataclasses.dataclass(frozen=True)
class PlacedBox:
    row: int  # index along the pallet's local +x (0 = nearest origin_x)
    col: int  # index along the pallet's local +y (0 = nearest origin_y)
    layer: int  # index along +z (0 = bottom layer, resting on the pallet deck)
    order: int  # placement order: layer outermost, then row, then col
    center_world: tuple[float, float, float]
    quat_wxyz: tuple[float, float, float, float]
    neighbor_class: NeighborClass
    # Unit vector (dx, dy) in the PALLET's local xy frame (before yaw_deg):
    # the direction the box is pushed during final seating -- toward
    # whichever already-placed neighbor(s) it must register flush against.
    approach_direction: tuple[float, float]


def generate_pattern(
    box: BoxSpec,
    pallet: PalletSpec,
    nx: int,
    ny: int,
    n_layers: int,
    box_yaw_deg: float = 0.0,
    default_approach: tuple[float, float] = (-1.0, 0.0),
) -> list[PlacedBox]:
    """Generate a simple nx * ny * n_layers stacking pattern.

    Every box has the same footprint and the same fixed yaw (`box_yaw_deg`,
    relative to the pallet frame). Boxes are placed in a grid that exactly
    tiles `pallet.size_x` x `pallet.size_y` (flush, or `pallet.gap` apart);
    raises ValueError if the requested grid does not fit, so a mis-measured
    box or pallet dimension fails loudly instead of silently overlapping
    the pallet edge.

    `default_approach` is the reference direction used for the very first
    box of each layer (no neighbor yet to register against) -- e.g. the
    pallet's own fixed back rail or registration edge, in the pallet's
    local xy frame.
    """
    if nx < 1 or ny < 1 or n_layers < 1:
        raise ValueError(f"nx, ny, n_layers must all be >= 1, got {(nx, ny, n_layers)}")

    # Grid tiles the USABLE footprint (measured footprint inset by each
    # edge's margin_*), not the raw measured size_x/size_y directly -- see
    # PalletSpec's margin_x0/x1/y0/y1 (2026-07-23).
    usable_size_x = pallet.usable_size_x
    usable_size_y = pallet.usable_size_y
    footprint_x = nx * box.size_x + (nx - 1) * pallet.gap
    footprint_y = ny * box.size_y + (ny - 1) * pallet.gap
    if footprint_x > usable_size_x + 1e-9 or footprint_y > usable_size_y + 1e-9:
        raise ValueError(
            f"{nx}x{ny} grid of {box.size_x:.3f}x{box.size_y:.3f} boxes "
            f"(gap={pallet.gap:.3f}) needs a {footprint_x:.3f}x{footprint_y:.3f} "
            f"footprint, but the pallet's usable area (measured "
            f"{pallet.size_x:.3f}x{pallet.size_y:.3f}, margins "
            f"x0={pallet.margin_x0:.3f}/x1={pallet.margin_x1:.3f}/"
            f"y0={pallet.margin_y0:.3f}/y1={pallet.margin_y1:.3f}) only "
            f"offers {usable_size_x:.3f}x{usable_size_y:.3f}."
        )

    yaw = math.radians(pallet.yaw_deg)
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    box_quat = _yaw_quat_wxyz(pallet.yaw_deg + box_yaw_deg)
    usable_origin_x = pallet.usable_origin_x
    usable_origin_y = pallet.usable_origin_y

    placed: list[PlacedBox] = []
    filled: set[tuple[int, int, int]] = set()
    order = 0
    for layer in range(n_layers):
        for row in range(nx):
            for col in range(ny):
                local_x = row * (box.size_x + pallet.gap) + box.size_x / 2.0
                local_y = col * (box.size_y + pallet.gap) + box.size_y / 2.0
                world_x = usable_origin_x + local_x * cos_yaw - local_y * sin_yaw
                world_y = usable_origin_y + local_x * sin_yaw + local_y * cos_yaw
                world_z = pallet.top_z + layer * box.size_z + box.size_z / 2.0

                has_x = (row - 1, col, layer) in filled
                has_y = (row, col - 1, layer) in filled
                if has_x and has_y:
                    neighbor_class = NeighborClass.CORNER
                elif has_x:
                    neighbor_class = NeighborClass.X
                elif has_y:
                    neighbor_class = NeighborClass.Y
                else:
                    neighbor_class = NeighborClass.NONE

                placed.append(
                    PlacedBox(
                        row=row,
                        col=col,
                        layer=layer,
                        order=order,
                        center_world=(world_x, world_y, world_z),
                        quat_wxyz=box_quat,
                        neighbor_class=neighbor_class,
                        approach_direction=_approach_direction(has_x, has_y, default_approach),
                    )
                )
                filled.add((row, col, layer))
                order += 1
    return placed


def _approach_direction(
    has_x_neighbor: bool,
    has_y_neighbor: bool,
    default: tuple[float, float],
) -> tuple[float, float]:
    dx = -1.0 if has_x_neighbor else 0.0
    dy = -1.0 if has_y_neighbor else 0.0
    if dx == 0.0 and dy == 0.0:
        return default
    norm = math.hypot(dx, dy)
    return (dx / norm, dy / norm)


def _yaw_quat_wxyz(yaw_deg: float) -> tuple[float, float, float, float]:
    half = math.radians(yaw_deg) / 2.0
    return (math.cos(half), 0.0, 0.0, math.sin(half))
