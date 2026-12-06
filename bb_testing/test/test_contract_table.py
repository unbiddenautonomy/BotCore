"""The contract table must stay consistent: unique names, known stages, known codes."""
from bb_testing import contract

STAGES = ('sense', 'perceive', 'plan', 'act', 'safety', 'hmi')
CODES = ('SUCCESS', 'NOT_FOUND', 'UNREACHABLE', 'GRASP_FAILED', 'BLOCKED', 'TIMEOUT',
         'PREEMPTED', 'SAFETY_STOP', 'UNSUPPORTED', 'FAULT')


def test_names_are_unique_and_namespaced():
    entries = contract.ACTIONS + contract.SERVICES
    names = [entry.name for entry in entries] + [contract.SET_CONTROL_MODE]
    assert len(names) == len(set(names))
    for name in names:
        stage, _, leaf = name.lstrip('/').partition('/')
        assert stage in STAGES, name
        assert leaf and leaf == leaf.lower(), name


def test_counts_match_the_architecture():
    assert len(contract.ACTIONS) == 14
    assert len(contract.SERVICES) + 1 == 5


def test_stub_codes_are_skill_codes():
    for entry in contract.ACTIONS + contract.SERVICES:
        assert entry.stub_code in CODES, entry
