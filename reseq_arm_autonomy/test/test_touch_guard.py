"""The Touch contact guard: creep moves and their limit."""

import numpy as np

from reseq_arm_autonomy.touch_guard import (
    CREEP_STEP_M,
    MAX_CREEPS,
    MIN_STEPS_BEFORE_CONTACT,
    TouchGuard,
)


def test_creep_is_a_small_move_forward_along_the_beak_axis():
    move = TouchGuard().creep_move()
    assert np.allclose(move.translation, [CREEP_STEP_M, 0.0, 0.0])
    assert np.allclose(move.rotation, 0.0)
    assert not move.done


def test_creep_stops_after_the_maximum_number_of_steps():
    guard = TouchGuard()
    moves = [guard.creep_move() for _ in range(MAX_CREEPS)]
    assert all(move is not None for move in moves)
    assert guard.creep_move() is None


def test_the_creep_budget_is_4_cm():
    assert CREEP_STEP_M * MAX_CREEPS == 0.04


def test_each_guard_has_its_own_count():
    first, second = TouchGuard(max_creeps=1), TouchGuard(max_creeps=1)
    assert first.creep_move() is not None
    assert first.creep_move() is None
    assert second.creep_move() is not None


def test_a_stall_in_the_first_moves_is_not_contact():
    guard = TouchGuard()
    assert not guard.is_contact(0)
    assert not guard.is_contact(MIN_STEPS_BEFORE_CONTACT - 1)
    assert guard.is_contact(MIN_STEPS_BEFORE_CONTACT)
    assert guard.is_contact(12)
