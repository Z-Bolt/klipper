# -*- coding: utf-8 -*-
"""Offline tests for klippy/extras/nozzle_clean.py.

Self-contained: a tiny stub of the Klipper host (config, printer, toolhead,
gcode) is enough, nothing else is needed.

    cd test/zbolt
    python3 test_nozzle_clean.py
"""
import io
import os
import random
import sys
import types

sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8',
                              errors='replace')
EXTRAS = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      '..', '..', 'klippy', 'extras')
sys.path.insert(0, os.path.abspath(os.environ.get('TC_EXTRAS', EXTRAS)))

import nozzle_clean as nc

RESULTS = []


def check(name, condition, detail=''):
    RESULTS.append((name, bool(condition), detail))


# ----------------------------------------------------------------------
# Host stubs
# ----------------------------------------------------------------------
class ConfigError(Exception):
    pass


class CommandError(Exception):
    pass


_MISSING = object()


class Config:
    def __init__(self, printer, name, options):
        self.printer, self.name, self.options = printer, name, options

    def get_printer(self):
        return self.printer

    def get_name(self):
        return self.name

    def error(self, msg):
        return ConfigError(msg)

    def _raw(self, option, default):
        if option in self.options:
            return self.options[option]
        if default is _MISSING:
            raise ConfigError("Option '%s' missing" % (option,))
        return default

    def getfloat(self, option, default=_MISSING, minval=None, above=None):
        value = self._raw(option, default)
        if value is None:
            return None
        value = float(value)
        if minval is not None and value < minval:
            raise ConfigError("%s below minval" % (option,))
        if above is not None and value <= above:
            raise ConfigError("%s not above %s" % (option, above))
        return value

    def getint(self, option, default=_MISSING, minval=None):
        value = int(self._raw(option, default))
        if minval is not None and value < minval:
            raise ConfigError("%s below minval" % (option,))
        return value

    def getfloatlist(self, option, default=_MISSING, count=None):
        value = self._raw(option, default)
        if isinstance(value, (list, tuple)):
            return [float(v) for v in value]
        parts = [float(p) for p in str(value).split(',') if p.strip()]
        if count is not None and len(parts) != count:
            raise ConfigError("%s needs %d values" % (option, count))
        return parts

    def getboolean(self, option, default=_MISSING):
        value = self._raw(option, default)
        if isinstance(value, str):
            return value.strip().lower() in ('1', 'true', 'yes', 'on')
        return bool(value)

    def getchoice(self, option, choices, default=_MISSING):
        value = self._raw(option, default)
        if value not in choices:
            raise ConfigError("bad choice %s" % (value,))
        return choices[value]


class Gcode:
    def __init__(self):
        self.commands = {}
        self.scripts = []
        self.info = []

    def register_command(self, cmd, func, desc=None):
        assert cmd not in self.commands, "duplicate %s" % (cmd,)
        self.commands[cmd] = func

    def run_script_from_command(self, script):
        self.scripts.append(script)

    def respond_info(self, msg):
        self.info.append(msg)


class Extruder:
    def __init__(self, can_extrude=True):
        self.can_extrude = can_extrude

    def get_status(self, eventtime):
        return {'can_extrude': self.can_extrude}


class Toolhead:
    def __init__(self):
        self.moves = []
        self.extruder = Extruder()

    def manual_move(self, coord, speed):
        self.moves.append((tuple(coord), speed))

    def get_extruder(self):
        return self.extruder


class Reactor:
    def monotonic(self):
        return 100.


class Printer:
    def __init__(self):
        self.objects = {'gcode': Gcode(), 'toolhead': Toolhead()}

    def get_reactor(self):
        return Reactor()

    def lookup_object(self, name, default=_MISSING):
        if name in self.objects:
            return self.objects[name]
        if default is _MISSING:
            raise KeyError(name)
        return default

    def add_object(self, name, obj):
        assert name not in self.objects, "duplicate %s" % (name,)
        self.objects[name] = obj


class GCmd:
    """Just enough of GCodeCommand for the NOZZLE_CLEAN handler."""

    def __init__(self, **params):
        self.params = {k: str(v) for k, v in params.items()}
        self.info = []

    def error(self, msg):
        return CommandError(msg)

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_int(self, name, default=None, minval=None, maxval=None):
        return int(self.params[name]) if name in self.params else default

    def get_float(self, name, default=None, minval=None):
        return float(self.params[name]) if name in self.params else default

    def respond_info(self, msg):
        self.info.append(msg)


# A container 100 x 40 at (50, 600); the strip lies at Y=620.
BASE = {
    'container_xy': '50, 600',
    'container_size': '100, 40',
    'strip_y': '620',
}


def make(options=None, name='nozzle_clean t0', printer=None):
    printer = printer or Printer()
    opts = dict(BASE)
    opts.update(options or {})
    cleaner = nc.load_config_prefix(Config(printer, name, opts))
    return printer, cleaner


def geometry(**kw):
    args = dict(container_xy=(50., 600.), container_size=(100., 40.),
                strip_y=620., front=(100., 610.), back_y=630.,
                edge_margin=2., min_x_step=10.)
    args.update(kw)
    return nc.Geometry(**args)


# ----------------------------------------------------------------------
# Path generator
# ----------------------------------------------------------------------
def test_path_shape():
    g = geometry()
    for passes in (0, 1, 2, 3, 7):
        path = nc.build_path(g, passes, rng=random.Random(passes))
        expect = 1 if passes == 0 else 4 * passes + 2
        check('passes=%d point count' % passes, len(path) == expect,
              '%d want %d' % (len(path), expect))
        check('passes=%d starts at front' % passes, path[0] == (100., 610.))
        check('passes=%d ends at front' % passes, path[-1] == (100., 610.))
        if not passes:
            continue
        # Every segment is a pure X shift or a pure Y move - never diagonal.
        segments = list(zip(path[:-1], path[1:]))
        check('passes=%d no diagonal segments' % passes,
              all(a[0] == b[0] or a[1] == b[1] for a, b in segments),
              str(path))
        # Every crossing of the strip is strictly along Y, at its own X.
        crossings = [(a, b) for a, b in segments
                     if (a[1] - g.strip_y) * (b[1] - g.strip_y) < 0]
        check('passes=%d: 2 crossings per pass' % passes,
              len(crossings) == 2 * passes, len(crossings))
        check('passes=%d crossings are strictly along Y' % passes,
              all(a[0] == b[0] for a, b in crossings), str(crossings))
        check('passes=%d crossings alternate front->back / back->front'
              % passes,
              all((a[1], b[1]) == ((610., 630.) if i % 2 == 0
                                   else (630., 610.))
                  for i, (a, b) in enumerate(crossings)), str(crossings))
        # X shifts happen on the front / back line, never on the strip.
        shifts = [(a, b) for a, b in segments if a[1] == b[1]]
        check('passes=%d shifts never run along the strip' % passes,
              all(a[1] in (610., 630.) for a, b in shifts), str(shifts))
        check('passes=%d each crossing has a new X' % passes,
              len({a[0] for a, b in crossings}) == len(crossings),
              str([a[0] for a, b in crossings]))
        check('passes=%d last stop before front is on front_y' % passes,
              path[-2][1] == 610., str(path[-2]))


def test_random_bounds_and_spread():
    g = geometry()
    xs = []
    for seed in range(200):
        path = nc.build_path(g, 4, rng=random.Random(seed))
        xs += [p[0] for p in path[1:-1]]
    check('all random X within margin',
          all(g.x_min <= x <= g.x_max for x in xs),
          '%.2f..%.2f' % (min(xs), max(xs)))
    check('random X reach the left part of the strip',
          min(xs) < g.x_min + 5., min(xs))
    check('random X reach the right part of the strip',
          max(xs) > g.x_max - 5., max(xs))
    # Even wear: the mean is near the middle and no 10 mm band is empty.
    mean = sum(xs) / len(xs)
    check('random X are centred', abs(mean - 100.) < 3., mean)
    bands = {int((x - g.x_min) // 10) for x in xs}
    check('every 10 mm band of the strip is used',
          bands >= set(range(int((g.x_max - g.x_min) // 10))), sorted(bands))


def test_random_is_really_random():
    g = geometry()
    a = nc.build_path(g, 3, rng=random.Random(1))
    b = nc.build_path(g, 3, rng=random.Random(2))
    c = nc.build_path(g, 3, rng=random.Random(1))
    check('different seeds give different paths', a != b)
    check('same seed reproduces the path', a == c)
    check('default rng is not constant',
          len({tuple(nc.build_path(g, 3)) for _ in range(20)}) > 1)


def test_min_x_step():
    g = geometry(min_x_step=30.)
    ok = True
    for seed in range(300):
        path = nc.build_path(g, 5, rng=random.Random(seed))
        # X of each crossing, in order, and the front X before the first.
        crossing_x = [a[0] for a, b in zip(path[:-1], path[1:])
                      if a[0] == b[0] and a[1] != b[1]]
        for p, q in zip([path[0][0]] + crossing_x, crossing_x):
            if abs(p - q) < 30. - 1e-9:
                ok = False
    check('consecutive crossing X differ by at least min_x_step', ok)
    narrow = geometry(container_size=(20., 40.), min_x_step=500.)
    path = nc.build_path(narrow, 3, rng=random.Random(0))
    check('huge min_x_step on a narrow container still works',
          all(narrow.x_min <= p[0] <= narrow.x_max for p in path[1:-1]))


def test_unknown_pattern_registry():
    nc.PATTERNS['zigzag_test'] = lambda g, n, rng: [g.front, g.front]
    check('custom pattern is dispatched',
          nc.build_path(geometry(), 3, 'zigzag_test') ==
          [(100., 610.), (100., 610.)])
    del nc.PATTERNS['zigzag_test']


# ----------------------------------------------------------------------
# Config
# ----------------------------------------------------------------------
def test_defaults():
    printer, c = make()
    g = c.geometry
    check('default front X = container centre', g.front[0] == 100.,
          g.front)
    check('default front Y = middle of near half', g.front[1] == 610.,
          g.front)
    check('default back Y = middle of far half', g.back_y == 630., g.back_y)
    check('default passes', c.passes == 3)
    check('default does not extrude',
          c.purge_length == 0. and c.retract_length == 0.)
    check('tool number from section name', c.tool_number == 0)
    check('registered under tool name',
          printer.objects['nozzle_clean_registry'].cleaners['t0'] is c)


def test_explicit_options():
    _, c = make({'clean_nozzle_front': '70, 605', 'clean_nozzle_back': '636',
                 'passes': 5, 'purge_length': 12, 'retract_length': 4})
    check('explicit front', c.geometry.front == (70., 605.))
    check('explicit back', c.geometry.back_y == 636.)
    check('explicit passes', c.passes == 5)
    check('explicit purge/retract',
          c.purge_length == 12. and c.retract_length == 4.)


def test_config_validation():
    bad = {
        'strip outside container': {'strip_y': '700'},
        'front beyond strip': {'clean_nozzle_front': '100, 625'},
        'front outside in X': {'clean_nozzle_front': '10, 610'},
        'back before strip': {'clean_nozzle_back': '610'},
        'back beyond wall': {'clean_nozzle_back': '641'},
        'margin eats the width': {'edge_margin': '60'},
        'zero width': {'container_size': '0, 40'},
    }
    for name, opts in bad.items():
        try:
            make(opts)
            check('rejects: %s' % name, False, 'accepted')
        except ConfigError as exc:
            check('rejects: %s' % name, True, str(exc))


def test_two_heads_share_one_command():
    printer, t0 = make(name='nozzle_clean t0')
    _, t1 = make({'container_xy': '400, 600'}, name='nozzle_clean t1',
                 printer=printer)
    check('NOZZLE_CLEAN registered once',
          list(printer.objects['gcode'].commands) == ['NOZZLE_CLEAN'])
    check('both heads registered',
          set(printer.objects['nozzle_clean_registry'].cleaners) ==
          {'t0', 't1'})
    check('t1 has its own geometry', t1.geometry.front[0] == 450.,
          t1.geometry.front)


# ----------------------------------------------------------------------
# Command and motion
# ----------------------------------------------------------------------
def test_clean_motion():
    printer, c = make({'passes': 2, 'travel_speed': 250, 'wipe_speed': 40})
    path = c.clean(rng=random.Random(5))
    moves = printer.objects['toolhead'].moves
    check('moves = every point', len(moves) == len(path) == 10, len(moves))
    check('goes to front first, at travel speed',
          moves[0] == ((100., 610., None), 250.), moves[0])
    check('wipe passes at wipe speed', all(m[1] == 40. for m in moves[1:]))
    check('returns to front at the end', moves[-1][0] == (100., 610., None))
    check('Z is never touched', all(m[0][2] is None for m in moves))
    check('no extrusion by default', not printer.objects['gcode'].scripts)


def test_default_speeds_follow_toolchanger():
    # Same speed the old wipe_moves used: the toolchanger's travel_speed.
    printer, c = make()
    printer.objects['zbolt_toolchanger'] = types.SimpleNamespace(
        travel_speed=300.)
    c.clean(rng=random.Random(1))
    speeds = {m[1] for m in printer.objects['toolhead'].moves}
    check('default: every move at toolchanger travel_speed',
          speeds == {300.}, speeds)

    printer, c = make()
    printer.objects['zbolt_toolchanger'] = types.SimpleNamespace(
        travel_speed=420.)
    c.clean(rng=random.Random(1))
    speeds = {m[1] for m in printer.objects['toolhead'].moves}
    check('default follows a changed travel_speed', speeds == {420.}, speeds)

    printer, c = make()
    c.clean(rng=random.Random(1))
    speeds = {m[1] for m in printer.objects['toolhead'].moves}
    check('without toolchanger: 300 mm/s', speeds == {300.}, speeds)

    printer, c = make({'wipe_speed': 120})
    printer.objects['zbolt_toolchanger'] = types.SimpleNamespace(
        travel_speed=300.)
    c.clean(rng=random.Random(1))
    moves = printer.objects['toolhead'].moves
    check('explicit wipe_speed overrides only the path',
          moves[0][1] == 300. and all(m[1] == 120. for m in moves[1:]),
          str(moves[:3]))


def test_extrusion_defaults_and_overrides():
    printer, c = make({'purge_length': 10, 'purge_speed': 5,
                       'retract_length': 3, 'retract_speed': 30})
    c.clean(rng=random.Random(0))
    script = printer.objects['gcode'].scripts[-1]
    check('config purge used', 'G1 E10.0000 F300.0' in script, script)
    check('config retract used', 'G1 E-3.0000 F1800.0' in script, script)
    check('gcode state saved and restored',
          script.startswith('SAVE_GCODE_STATE') and
          script.rstrip().endswith('RESTORE_GCODE_STATE NAME=_NOZZLE_CLEAN'),
          script)
    check('relative extrusion forced', 'M83' in script)
    c.clean(purge=25., retract=0., rng=random.Random(0))
    script = printer.objects['gcode'].scripts[-1]
    check('macro PURGE overrides config', 'G1 E25.0000' in script, script)
    check('macro RETRACT=0 disables retract', 'E-' not in script, script)

def test_cold_nozzle_skips_extrusion():
    printer, c = make({'purge_length': 10})
    printer.objects['toolhead'].extruder.can_extrude = False
    c.clean(rng=random.Random(0))
    check('no extrusion script on cold nozzle',
          not printer.objects['gcode'].scripts)
    check('the user is told', any('холодное' in m
                                  for m in printer.objects['gcode'].info))
    check('cleaning moves still happen',
          len(printer.objects['toolhead'].moves) > 1)


def test_dry_run_does_not_move():
    printer, c = make({'purge_length': 10})
    path = c.clean(dry_run=True)
    check('dry run returns a path', len(path) == 14, len(path))
    check('dry run makes no moves', not printer.objects['toolhead'].moves)
    check('dry run runs no scripts', not printer.objects['gcode'].scripts)


def test_command():
    printer, t0 = make({'purge_length': 8})
    _, t1 = make({'container_xy': '400, 600'}, name='nozzle_clean t1',
                 printer=printer)
    cmd = printer.objects['gcode'].commands['NOZZLE_CLEAN']
    toolhead = printer.objects['toolhead']

    cmd(GCmd(TOOL=1, PASSES=1, SEED=3))
    check('TOOL=1 uses the second container',
          toolhead.moves[0][0][0] == 450., toolhead.moves[0])
    check('PASSES=1 -> 6 moves', len(toolhead.moves) == 6,
          len(toolhead.moves))

    del toolhead.moves[:]
    cmd(GCmd(NAME='t0', PASSES=0, PURGE=40))
    check('PASSES=0 only goes to front', len(toolhead.moves) == 1)
    check('PURGE param passed on',
          'G1 E40.0000' in printer.objects['gcode'].scripts[-1])

    del toolhead.moves[:]
    g = GCmd(TOOL=0, DRY_RUN=1)
    cmd(g)
    check('DRY_RUN=1 prints the plan', g.info and 'DRY_RUN' in g.info[0])
    check('DRY_RUN=1 does not move', not toolhead.moves)

    a, b = GCmd(TOOL=0, SEED=9, DRY_RUN=1), GCmd(TOOL=0, SEED=9, DRY_RUN=1)
    cmd(a)
    cmd(b)
    check('SEED makes the plan reproducible', a.info == b.info)

    try:
        cmd(GCmd(TOOL=5))
        check('unknown tool is an error', False)
    except CommandError as exc:
        check('unknown tool is an error', 't5' in str(exc), str(exc))


def test_command_without_tool_uses_active_tool():
    printer, t0 = make()
    _, t1 = make({'container_xy': '400, 600'}, name='nozzle_clean t1',
                 printer=printer)
    printer.objects['zbolt_toolchanger'] = types.SimpleNamespace(
        active_tool=1)
    cmd = printer.objects['gcode'].commands['NOZZLE_CLEAN']
    cmd(GCmd(PASSES=0))
    check('active tool picks the container',
          printer.objects['toolhead'].moves[0][0][0] == 450.)
    printer.objects['zbolt_toolchanger'].active_tool = None
    try:
        cmd(GCmd(PASSES=0))
        check('no tool and no active tool is an error', False)
    except CommandError:
        check('no tool and no active tool is an error', True)


def test_status_for_macros():
    _, c = make()
    st = c.get_status()
    check('status exposes front for load/unload macros',
          (st['front_x'], st['front_y'], st['back_y'], st['strip_y']) ==
          (100., 610., 630., 620.), st)


# ----------------------------------------------------------------------
# zbolt_toolchanger integration
# ----------------------------------------------------------------------
def test_toolchanger_uses_nozzle_clean():
    import zbolt_toolchanger as tc
    printer, c = make()
    # Klipper itself stores every section object under its section name.
    printer.objects['nozzle_clean t0'] = c
    moves = []
    fake = types.SimpleNamespace(
        printer=printer, travel_speed=300.,
        is_nozzle_clean_enabled=lambda: True,
        _move=lambda x=None, y=None, speed=None: moves.append((x, y, speed)))
    tool = types.SimpleNamespace(number=0, safe_xy=(190., 630.),
                                 wipe_moves=[(10., 38.), (-10., 38.)])
    tc.ZBoltToolchanger._wipe_dock(fake, tool)
    check('section replaces wipe_moves on park',
          not moves and len(printer.objects['toolhead'].moves) == 14,
          '%d legacy, %d new' % (len(moves),
                                 len(printer.objects['toolhead'].moves)))

    # Tool 1 has no section -> its legacy wipe_moves stay.
    tool1 = types.SimpleNamespace(number=1, safe_xy=(404., 630.),
                                  wipe_moves=[(10., 38.), (-10., 38.)])
    tc.ZBoltToolchanger._wipe_dock(fake, tool1)
    check('tool without section keeps wipe_moves',
          moves == [(414., 668., 300.), (394., 668., 300.)], str(moves))


def test_toolchanger_flag_switches_nozzle_clean_off():
    import zbolt_toolchanger as tc
    printer, c = make()
    printer.objects['nozzle_clean t0'] = c
    moves = []
    flag = {'on': True}
    fake = types.SimpleNamespace(
        printer=printer, travel_speed=300.,
        is_nozzle_clean_enabled=lambda: flag['on'],
        _move=lambda x=None, y=None, speed=None: moves.append((x, y, speed)))
    tool = types.SimpleNamespace(number=0, safe_xy=(190., 630.),
                                 wipe_moves=[(10., 38.), (-10., 38.)])
    flag['on'] = False
    tc.ZBoltToolchanger._wipe_dock(fake, tool)
    check('flag off: no nozzle_clean motion',
          not printer.objects['toolhead'].moves)
    check('flag off: park falls back to wipe_moves',
          moves == [(200., 668., 300.), (180., 668., 300.)], str(moves))
    flag['on'] = True
    del moves[:]
    tc.ZBoltToolchanger._wipe_dock(fake, tool)
    check('flag on again: nozzle_clean runs, wipe_moves do not',
          printer.objects['toolhead'].moves and not moves)


def test_toolchanger_flag_is_config_driven():
    import zbolt_toolchanger as tc
    scripts, said = [], []
    fake = types.SimpleNamespace(
        nozzle_clean_enabled=False,  # as read from nozzle_clean_on_park
        gcode=types.SimpleNamespace(
            run_script_from_command=lambda s: scripts.append(s)),
        _respond=lambda m: said.append(m))
    fake.is_nozzle_clean_enabled = (
        lambda: tc.ZBoltToolchanger.is_nozzle_clean_enabled(fake))
    check('config nozzle_clean_on_park: False -> off',
          fake.is_nozzle_clean_enabled() is False)
    tc.ZBoltToolchanger.cmd_TOOLCHANGER_NOZZLE_CLEAN(fake, GCmd(ENABLE=1))
    check('command switches it on in memory',
          fake.is_nozzle_clean_enabled() is True)
    check('command stores nothing in save_variables', not scripts,
          str(scripts))
    tc.ZBoltToolchanger.cmd_TOOLCHANGER_NOZZLE_CLEAN(fake, GCmd(ENABLE=0))
    check('command switches it off again',
          fake.is_nozzle_clean_enabled() is False)
    tc.ZBoltToolchanger.cmd_TOOLCHANGER_NOZZLE_CLEAN(fake, GCmd())
    check('command without ENABLE only reports', len(said) == 3 and
          'выключена' in said[-1], str(said))


def test_per_head_on_park_option():
    import zbolt_toolchanger as tc
    printer, t0 = make({'on_park': 'False'})
    _, t1 = make({'container_xy': '400, 600'}, name='nozzle_clean t1',
                 printer=printer)
    printer.objects['nozzle_clean t0'] = t0
    printer.objects['nozzle_clean t1'] = t1
    check('on_park defaults to True', t1.on_park is True)
    check('on_park read from the section', t0.on_park is False)
    check('on_park is published in status',
          t0.get_status()['on_park'] is False)
    moves = []
    fake = types.SimpleNamespace(
        printer=printer, travel_speed=300.,
        is_nozzle_clean_enabled=lambda: True,
        _move=lambda x=None, y=None, speed=None: moves.append((x, y, speed)))
    tool0 = types.SimpleNamespace(number=0, safe_xy=(190., 630.),
                                  wipe_moves=[(10., 38.)])
    tc.ZBoltToolchanger._wipe_dock(fake, tool0)
    check('head with on_park False parks with wipe_moves',
          moves == [(200., 668., 300.)] and
          not printer.objects['toolhead'].moves, str(moves))
    tool1 = types.SimpleNamespace(number=1, safe_xy=(404., 630.),
                                  wipe_moves=[(10., 38.)])
    del moves[:]
    tc.ZBoltToolchanger._wipe_dock(fake, tool1)
    check('the other head still uses nozzle_clean',
          not moves and printer.objects['toolhead'].moves)
    # NOZZLE_CLEAN itself is not affected by on_park.
    printer.objects['gcode'].commands['NOZZLE_CLEAN'](GCmd(TOOL=0, PASSES=0))
    check('direct NOZZLE_CLEAN ignores on_park',
          len(printer.objects['toolhead'].moves) >= 1)


def test_tool_status_publishes_exit_point():
    import zbolt_toolchanger as tc

    def status(exit_xy):
        fake = types.SimpleNamespace(
            name='t0', number=0, extruder_name='extruder',
            is_docked=lambda: False,
            sensor=types.SimpleNamespace(raw_text=lambda: 'x'),
            park_xy=(-10., 650.), unpark_xy=(-10., 650.),
            safe_xy=(190., 630.), load_xy=(190., 650.), exit_xy=exit_xy)
        return tc.ToolchangerTool.get_status(fake)

    st = status((190., 645.))
    check('status has exit_x/exit_y from exit_xy',
          (st['exit_x'], st['exit_y']) == (190., 645.), str(st))
    st = status(None)
    check('exit_x/exit_y fall back to safe_xy',
          (st['exit_x'], st['exit_y']) == (190., 630.), str(st))


def main():
    for name, func in sorted(globals().items()):
        if name.startswith('test_') and callable(func):
            func()
    failed = [r for r in RESULTS if not r[1]]
    for name, ok, detail in RESULTS:
        print('%s  %s%s' % ('ok  ' if ok else 'FAIL', name,
                            '' if ok or not detail else '   <- %s' % detail))
    print('\n%d checks, %d failed' % (len(RESULTS), len(failed)))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
