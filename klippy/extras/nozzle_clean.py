# -*- coding: utf-8 -*-
# Z-Bolt nozzle cleaning against a silicone strip inside a waste container.
#
# One [nozzle_clean tN] section per head describes where the container is,
# where the strip lies and how the nozzle is dragged over it.  The cleaning
# can be started from anywhere with NOZZLE_CLEAN (macros, LOAD/UNLOAD, ...)
# and zbolt_toolchanger runs it automatically on park instead of the old
# wipe_moves whenever the section of the parked tool exists.
#
# The nozzle never wears the same groove into the strip: every target X
# (except the very first and the very last one) is drawn at random across the
# container width.
#
# Z is NOT touched here.  The caller decides the height (the macro that calls
# NOZZLE_CLEAN, or before_change_gcode of the tool).
#
# Coordinates are machine (kinematic) coordinates, like park_xy of the
# toolchanger: G-code offsets are ignored.
#
# Copyright (C) 2026
# This file may be distributed under the terms of the GNU GPLv3 license.

import random
import re

# ----------------------------------------------------------------------
# Geometry and trajectory generators (pure Python, no Klipper objects, so
# they can be unit tested offline).
# ----------------------------------------------------------------------


class Geometry:
    """Container + strip description.  front/back lie on opposite sides of
    the strip: front_y < strip_y < back_y."""

    def __init__(self, container_xy, container_size, strip_y, front,
                 back_y, edge_margin=2., min_x_step=10.):
        self.x0, self.y0 = container_xy
        self.width, self.height = container_size
        self.strip_y = strip_y
        self.front = (front[0], front[1])
        self.back_y = back_y
        self.edge_margin = edge_margin
        self.min_x_step = min_x_step

    @property
    def x_min(self):
        return self.x0 + self.edge_margin

    @property
    def x_max(self):
        return self.x0 + self.width - self.edge_margin

    @property
    def y_max(self):
        return self.y0 + self.height

    def validate(self):
        """Return a list of problems (empty when the geometry is sane)."""
        problems = []
        if self.width <= 0. or self.height <= 0.:
            problems.append("container_size must be positive")
        if not self.y0 < self.strip_y < self.y_max:
            problems.append("strip_y %.2f is outside the container "
                            "(Y %.2f..%.2f)" % (self.strip_y, self.y0,
                                                self.y_max))
        if self.edge_margin < 0. or self.x_min >= self.x_max:
            problems.append("edge_margin %.2f leaves no room across the "
                            "container width %.2f" % (self.edge_margin,
                                                      self.width))
        fx, fy = self.front
        if not self.x0 <= fx <= self.x0 + self.width:
            problems.append("clean_nozzle_front X %.2f is outside the "
                            "container (X %.2f..%.2f)"
                            % (fx, self.x0, self.x0 + self.width))
        if not self.y0 <= fy < self.strip_y:
            problems.append("clean_nozzle_front Y %.2f must lie between the "
                            "front wall %.2f and strip_y %.2f"
                            % (fy, self.y0, self.strip_y))
        if not self.strip_y < self.back_y <= self.y_max:
            problems.append("clean_nozzle_back %.2f must lie between "
                            "strip_y %.2f and the back wall %.2f"
                            % (self.back_y, self.strip_y, self.y_max))
        return problems


def _random_x(rng, geom, prev):
    """Random X across the container, at least min_x_step away from prev."""
    lo, hi = geom.x_min, geom.x_max
    if hi <= lo:
        return lo
    step = min(geom.min_x_step, (hi - lo) / 2.)
    for _ in range(32):
        x = rng.uniform(lo, hi)
        if prev is None or abs(x - prev) >= step:
            return x
    # Practically unreachable; keep the result deterministic and valid.
    return lo if abs(prev - lo) >= abs(prev - hi) else hi


def pattern_random_lines(geom, passes, rng):
    """Cross the strip strictly along Y, every time at a new random X.

    A pass is a way front -> back and back again, so N passes make 2N
    crossings.  Before each crossing the nozzle shifts along X to a random
    place on the line where it stands (front_y or back_y - never on the
    strip itself), then goes straight over the strip:

      front(X,Y) -> (r1,front_y) -> (r1,back_y) -> (r2,back_y)
                 -> (r2,front_y) -> ... -> (rN,front_y) -> front(X,Y)

    The first and the last point are exactly clean_nozzle_front; every
    other X is random.
    """
    fx, fy = geom.front
    points = [(fx, fy)]
    prev = fx
    at_front = True
    for _ in range(passes * 2):
        y_from = fy if at_front else geom.back_y
        y_to = geom.back_y if at_front else fy
        x = _random_x(rng, geom, prev)
        if x != prev:
            points.append((x, y_from))
        points.append((x, y_to))
        prev = x
        at_front = not at_front
    if passes:
        points.append((fx, fy))
    return points


# Add new nozzle paths here (other strip shapes, zig-zags, ...) and select
# them with "pattern:" in the section.  A pattern is a function
# (geometry, passes, random.Random) -> [(x, y), ...] whose first point is
# where the head starts cleaning.
PATTERNS = {
    'random_lines': pattern_random_lines,
}


def build_path(geom, passes, pattern='random_lines', rng=None):
    rng = rng if rng is not None else random.Random()
    return PATTERNS[pattern](geom, passes, rng)


# ----------------------------------------------------------------------
# Klipper object
# ----------------------------------------------------------------------

class NozzleClean:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.name = config.get_name().split()[-1]
        match = re.match(r'^[tT](\d+)$', self.name)
        self.tool_number = int(match.group(1)) if match else None

        container_xy = config.getfloatlist('container_xy', count=2)
        container_size = config.getfloatlist('container_size', count=2)
        strip_y = config.getfloat('strip_y')
        y0, height = container_xy[1], container_size[1]
        # By default the head drops its filament in the middle of the half
        # of the container nearest to the origin (the strip splits it in
        # two) and works on the strip from the far half.
        front = config.getfloatlist(
            'clean_nozzle_front',
            [container_xy[0] + container_size[0] / 2.,
             (y0 + strip_y) / 2.], count=2)
        back_y = config.getfloat('clean_nozzle_back',
                                 (strip_y + y0 + height) / 2.)
        self.geometry = Geometry(
            container_xy, container_size, strip_y, front, back_y,
            config.getfloat('edge_margin', 2., minval=0.),
            config.getfloat('min_x_step', 10., minval=0.))
        problems = self.geometry.validate()
        if problems:
            raise config.error("[%s]: %s" % (config.get_name(),
                                             "; ".join(problems)))

        # False: zbolt_toolchanger does not use this section on park (the
        # old wipe_moves run instead); NOZZLE_CLEAN still works from macros.
        self.on_park = config.getboolean('on_park', True)
        self.passes = config.getint('passes', 3, minval=0)
        self.pattern = config.getchoice(
            'pattern', {p: p for p in PATTERNS}, 'random_lines')
        # Unset speeds follow the toolchanger's travel_speed - the speed the
        # old wipe_moves used (300 mm/s unless the machine says otherwise).
        self.travel_speed_option = config.getfloat('travel_speed', None,
                                                   above=0.)
        self.wipe_speed_option = config.getfloat('wipe_speed', None,
                                                 above=0.)
        # Extrusion at clean_nozzle_front.  Zero = do not touch the filament.
        self.purge_length = config.getfloat('purge_length', 0., minval=0.)
        self.purge_speed = config.getfloat('purge_speed', 5., above=0.)
        self.retract_length = config.getfloat('retract_length', 0., minval=0.)
        self.retract_speed = config.getfloat('retract_speed', 30., above=0.)
        self.last_path = []

        registry = _get_registry(self.printer)
        registry.add(self)

    # ------------------------------------------------------------------
    def plan(self, passes=None, rng=None):
        """The list of (x, y) points of one cleaning."""
        passes = self.passes if passes is None else passes
        return build_path(self.geometry, passes, self.pattern, rng)

    def speeds(self):
        """(approach speed, speed along the path) in mm/s."""
        travel = self.travel_speed_option
        if travel is None:
            changer = self.printer.lookup_object('zbolt_toolchanger', None)
            travel = getattr(changer, 'travel_speed', None) or 300.
        wipe = self.wipe_speed_option
        return travel, (travel if wipe is None else wipe)

    def clean(self, passes=None, purge=None, retract=None, rng=None,
              dry_run=False):
        """Run (or, with dry_run, only plan) one cleaning.  Returns the
        path.  Uses the currently active extruder for purge / retract."""
        purge = self.purge_length if purge is None else purge
        retract = self.retract_length if retract is None else retract
        path = self.plan(passes, rng)
        self.last_path = path
        if dry_run:
            return path
        toolhead = self.printer.lookup_object('toolhead')
        travel_speed, wipe_speed = self.speeds()
        fx, fy = path[0]
        toolhead.manual_move([fx, fy, None], travel_speed)
        self._extrude(purge, retract)
        for x, y in path[1:]:
            toolhead.manual_move([x, y, None], wipe_speed)
        return path

    def _extrude(self, purge, retract):
        if purge <= 0. and retract <= 0.:
            return
        toolhead = self.printer.lookup_object('toolhead')
        status = toolhead.get_extruder().get_status(
            self.reactor.monotonic())
        if not status.get('can_extrude', True):
            self.gcode.respond_info(
                "NOZZLE_CLEAN %s: сопло холодное, выдавливание и откат "
                "пропущены" % (self.name,))
            return
        script = ["SAVE_GCODE_STATE NAME=_NOZZLE_CLEAN", "M83"]
        if purge > 0.:
            script.append("G1 E%.4f F%.1f" % (purge, self.purge_speed * 60.))
        if retract > 0.:
            script.append("G1 E-%.4f F%.1f"
                          % (retract, self.retract_speed * 60.))
        script.append("RESTORE_GCODE_STATE NAME=_NOZZLE_CLEAN")
        self.gcode.run_script_from_command("\n".join(script))

    # ------------------------------------------------------------------
    def get_status(self, eventtime=None):
        g = self.geometry
        return {
            'name': self.name,
            'tool_number': self.tool_number,
            'container_x': g.x0, 'container_y': g.y0,
            'container_width': g.width, 'container_height': g.height,
            'strip_y': g.strip_y,
            'front_x': g.front[0], 'front_y': g.front[1],
            'back_y': g.back_y,
            'on_park': self.on_park,
            'passes': self.passes, 'pattern': self.pattern,
            'purge_length': self.purge_length,
            'retract_length': self.retract_length,
        }


class NozzleCleanRegistry:
    """Owns the NOZZLE_CLEAN command shared by all [nozzle_clean ...]."""

    def __init__(self, printer):
        self.printer = printer
        self.cleaners = {}
        printer.lookup_object('gcode').register_command(
            'NOZZLE_CLEAN', self.cmd_NOZZLE_CLEAN,
            desc=self.cmd_NOZZLE_CLEAN_help)

    def add(self, cleaner):
        self.cleaners[cleaner.name.lower()] = cleaner

    def find(self, gcmd):
        name = gcmd.get('NAME', None)
        tool = gcmd.get_int('TOOL', None, minval=0)
        if name is None and tool is None:
            changer = self.printer.lookup_object('zbolt_toolchanger', None)
            tool = getattr(changer, 'active_tool', None)
            if tool is None and len(self.cleaners) == 1:
                return next(iter(self.cleaners.values()))
            if tool is None:
                raise gcmd.error("NOZZLE_CLEAN: укажите TOOL=n или NAME=...")
        if name is None:
            name = 't%d' % (tool,)
        cleaner = self.cleaners.get(name.lower())
        if cleaner is None:
            raise gcmd.error("NOZZLE_CLEAN: нет секции [nozzle_clean %s]"
                             % (name,))
        return cleaner

    cmd_NOZZLE_CLEAN_help = ("Чистка сопла о силиконовую полоску: "
                             "NOZZLE_CLEAN [TOOL=n|NAME=tN] [PASSES=] "
                             "[PURGE=мм] [RETRACT=мм] [SEED=] [DRY_RUN=1]")

    def cmd_NOZZLE_CLEAN(self, gcmd):
        cleaner = self.find(gcmd)
        passes = gcmd.get_int('PASSES', None, minval=0)
        purge = gcmd.get_float('PURGE', None, minval=0.)
        retract = gcmd.get_float('RETRACT', None, minval=0.)
        seed = gcmd.get_int('SEED', None)
        dry_run = gcmd.get_int('DRY_RUN', 0, minval=0, maxval=1)
        rng = random.Random(seed) if seed is not None else None
        path = cleaner.clean(passes, purge, retract, rng, bool(dry_run))
        if dry_run:
            lines = ["NOZZLE_CLEAN %s (DRY_RUN, без движения): %d точек"
                     % (cleaner.name, len(path))]
            lines += ["  %2d: X%.2f Y%.2f" % (i, x, y)
                      for i, (x, y) in enumerate(path)]
            gcmd.respond_info("\n".join(lines))


def _get_registry(printer):
    registry = printer.lookup_object('nozzle_clean_registry', None)
    if registry is None:
        registry = NozzleCleanRegistry(printer)
        printer.add_object('nozzle_clean_registry', registry)
    return registry


def load_config_prefix(config):
    return NozzleClean(config)
