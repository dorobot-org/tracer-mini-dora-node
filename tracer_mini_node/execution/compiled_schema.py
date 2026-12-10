"""The generated codec's schema checks (wire._validate + wire._semantic), compiled once into closures.

wire.py is a generated copy and stays unchanged; it interprets the schema rule tree on every message. P4B shakedown 6
(user decision 2026-12-05): with a regular 100 Hz IMU the chassis process ran at 106% of a core, and two
DriverFeedback validations were about two thirds of each feedback_imu. Each rule here is the same check in the same
order with the same exception and message as wire._validate; wire._semantic itself runs after every ref, as there.
tests/runtime_v2/test_publication_cost.py pins outcome equality with the codec on the normative vectors and on
mutations of every field.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/compiled_schema.py), unchanged.
"""
import math
import re
from . import wire

_U64 = re.compile(r'0|[1-9][0-9]{0,19}').fullmatch
_ID = re.compile(r'[A-Za-z0-9_.:-]{1,128}').fullmatch
_SHA256 = re.compile(r'[0-9a-f]{64}').fullmatch
_CHECK_ERRORS = (ValueError, KeyError, TypeError)
_finite = math.isfinite


def uint64(value):
    """wire.uint64 with a precompiled pattern."""
    if not isinstance(value, str) or not _U64(value):
        raise ValueError('canonical uint64 string required')
    result = int(value)
    if result > wire.U64_MAX:
        raise ValueError('uint64 overflow')
    return result


def tree(value, depth=0):
    """wire._tree: the same checks in the same order, with exact JSON types handled inline. Any other type (a str, dict
    or list subclass, a tuple, ...) is handed to wire._tree itself at its depth."""
    if depth > 64: raise ValueError('JSON nesting limit')
    t = type(value)
    if t is dict:
        d = depth + 1
        for key, item in value.items():
            if not isinstance(key, str): raise ValueError('non-string key')
            if type(key) is str:
                if d > 64: raise ValueError('JSON nesting limit')
                key.encode('utf-8', errors='strict')
            else: wire._tree(key, d)
            _item(item, d)
    elif t is list:
        d = depth + 1
        for item in value: _item(item, d)
    elif t is str or t is int or t is float or t is bool or value is None: _item(value, depth)
    else: wire._tree(value, depth)


def _item(value, depth):
    t = type(value)
    if t is str:
        if depth > 64: raise ValueError('JSON nesting limit')
        value.encode('utf-8', errors='strict')
    elif t is int or t is float:
        if depth > 64: raise ValueError('JSON nesting limit')
        if not _finite(value): raise ValueError('non-finite number')
    elif t is bool or value is None:
        if depth > 64: raise ValueError('JSON nesting limit')
    else: tree(value, depth)


def _missing(rule, key):
    # A rule without a key the interpreter reads fails when used, not at import (KeyError, as rule[key] there).
    def fail(value): rule[key]
    return fail


def _scalar(rule):
    if 'type' not in rule: return _missing(rule, 'type')
    kind = rule['type']
    if kind == 'u64':
        low = rule.get('min', 0)
        def check(value):
            if uint64(value) < low: raise ValueError('uint64 lower bound')
    elif kind == 'id':
        def check(value):
            if type(value) is not str or not _ID(value): raise ValueError('identifier')
    elif kind == 'sha256':
        def check(value):
            if type(value) is not str or not _SHA256(value): raise ValueError('sha256')
    elif kind == 'text':
        high = rule.get('max', 1024)
        def check(value):
            if type(value) is not str or not 0 < len(value.encode()) <= high: raise ValueError('text length')
    elif kind == 'bool':
        def check(value):
            if type(value) is not bool: raise ValueError('boolean required')
    elif kind == 'null':
        def check(value):
            if value is not None: raise ValueError('null required')
    elif kind == 'number':
        low = rule.get('min', -math.inf); finite = math.isfinite
        def check(value):
            if type(value) not in (int, float) or not finite(value) or value < low: raise ValueError('finite number required')
    elif kind == 'json':
        def check(value): pass
    else:
        def check(value): raise ValueError('unknown rule')
    return check


def _path(parts):
    def get(value):
        for part in parts: value = value[part]
        return value
    return get


def _with_checks(rule, base):
    checks = rule.get('checks', [])
    if not checks: return base
    compiled = []
    for op, left, right in checks:
        compiled.append((op, _path(left.split('.')), _path(right.split('.')), 'inconsistent ' + left + '/' + right))
    def check(value):
        base(value)
        for op, left, right, message in compiled:
            a, b = left(value), right(value)
            good = (type(a) is type(b) and a == b) if op == 'eq' else (uint64(a) < uint64(b) if op == 'lt' else uint64(a) <= uint64(b))
            if not good: raise ValueError(message)
    return check


def _predicate(rule):
    """For a one_of alternative that is a plain scalar rule: True where its check passes, False where it raises
    ValueError, without raising (the result one_of draws from it is the same). None: use the check itself."""
    if set(rule) - {'type', 'min'}: return None
    kind = rule.get('type')
    if kind == 'null' and set(rule) == {'type'}: return lambda value: value is None
    if kind == 'bool' and set(rule) == {'type'}: return lambda value: type(value) is bool
    if kind == 'id' and set(rule) == {'type'}: return lambda value: type(value) is str and _ID(value) is not None
    if kind == 'number':
        low = rule.get('min', -math.inf)
        # math.isfinite raises OverflowError past float range, as in the check (one_of does not catch it there either)
        return lambda value: type(value) in (int, float) and _finite(value) and not value < low
    return None


def _compile(rule):
    if 'ref' in rule:
        name = rule['ref']; semantic = wire._semantic
        def ref(value):
            COMPILED[name](value)
            semantic(name, value)
        return ref
    if 'one_of' in rule:
        candidates = [(_predicate(c), _compile(c)) for c in rule['one_of']]
        def one_of(value):
            for accepts, candidate in candidates:
                if accepts is not None:
                    if accepts(value): return
                    continue
                try:
                    candidate(value)
                    return
                except _CHECK_ERRORS: pass
            raise ValueError('no matching message variant')
        return one_of
    if 'enum' in rule:
        items = list(rule['enum'])
        def base(value):
            if not any(type(value) is type(item) and value == item for item in items): raise ValueError('invalid literal')
    elif 'fields' in rule:
        required, optional = rule['fields'], rule.get('optional', {})
        need, allowed = set(required), set(required) | set(optional)
        rules = {key: _compile(r) for key, r in optional.items()}
        rules.update((key, _compile(r)) for key, r in required.items())  # a required rule wins, as required.get first
        def base(value):
            if type(value) is not dict: raise ValueError('object required')
            keys = value.keys()
            if not keys >= need or keys - allowed: raise ValueError('missing or unexpected field')
            for key, item in value.items(): rules[key](item)
    elif 'map' in rule:
        item_rule = _compile(rule['map']); key_rule = _scalar({'type': 'id'})
        def base(value):
            if type(value) is not dict or len(value) > rule['max']: raise ValueError('invalid map')
            for key, item in value.items():
                key_rule(key); item_rule(item)
    else:
        base = _scalar(rule)
    return _with_checks(rule, base)


COMPILED = {}
COMPILED.update((name, _compile(rule)) for name, rule in wire.SCHEMA.items())


def validate(kind, value):
    """Same as wire._validate(wire.SCHEMA[kind], value); wire._semantic(kind, value)."""
    COMPILED[kind](value)
    wire._semantic(kind, value)
