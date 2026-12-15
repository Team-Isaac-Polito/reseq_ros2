import numpy as np

from reseq_arm_autonomy.experts import perturbation_move
from reseq_arm_autonomy.policies import ExpertPolicy

STEP_LIMITS = (0.02, 0.10)


def far_goal():
    goal = np.eye(4)
    goal[0, 3] = 0.3
    return goal


def test_perturbation_is_between_40_and_100_percent_of_a_step():
    rng = np.random.default_rng(1)
    for _ in range(50):
        move = perturbation_move(rng, *STEP_LIMITS)
        length = float(np.linalg.norm(move.translation))
        assert 0.4 * 0.02 - 1e-9 <= length <= 0.02 + 1e-9
        assert not move.done


def test_without_perturbation_the_expert_moves_itself():
    policy = ExpertPolicy(far_goal(), perturb_prob=0.0)
    move, info = policy.decide(None, np.eye(4), '', None)
    assert not info['perturbed']
    assert np.allclose(move.translation, info['expert_translation'])


def test_with_probability_one_the_push_replaces_the_move_but_not_the_label():
    policy = ExpertPolicy(far_goal(), perturb_prob=1.0, perturb_steps=3)
    move, info = policy.decide(None, np.eye(4), '', None)
    assert info['perturbed']
    assert not np.allclose(move.translation, info['expert_translation'])
    assert np.isclose(info['expert_translation'][0], 0.3)


def test_pushes_only_in_the_first_steps():
    policy = ExpertPolicy(far_goal(), perturb_prob=1.0, perturb_steps=2)
    flags = []
    for _ in range(4):
        _, info = policy.decide(None, np.eye(4), '', None)
        flags.append(info['perturbed'])
    assert flags == [True, True, False, False]


def test_never_pushes_on_the_done_answer():
    policy = ExpertPolicy(np.eye(4), perturb_prob=1.0)
    move, info = policy.decide(None, np.eye(4), '', None)
    assert move.done
    assert not info['perturbed']
    assert info['expert_done']


class FakeLearner:
    def __init__(self, move):
        self.move = move

    def decide(self, image, tip_pose, instruction, q):
        return self.move, {}


def test_dagger_executes_the_model_move_and_labels_with_the_expert():
    from reseq_arm_autonomy.moves import Move
    from reseq_arm_autonomy.policies import DaggerPolicy

    model_move = Move(translation=np.array([0.0, 0.01, 0.0]))
    policy = DaggerPolicy(far_goal(), FakeLearner(model_move))
    move, info = policy.decide(None, np.eye(4), '', None)
    assert np.allclose(move.translation, [0.0, 0.01, 0.0])
    assert np.isclose(info['expert_translation'][0], 0.3)
    assert not info['expert_done']


def test_dagger_ends_when_the_expert_is_done_and_ignores_an_early_model_done():
    from reseq_arm_autonomy.moves import Move
    from reseq_arm_autonomy.policies import DaggerPolicy

    early = DaggerPolicy(far_goal(), FakeLearner(Move(done=True)))
    move, info = early.decide(None, np.eye(4), '', None)
    assert not move.done
    assert info['model_done']
    finished = DaggerPolicy(np.eye(4), FakeLearner(Move(translation=np.array([0.01, 0, 0]))))
    move, info = finished.decide(None, np.eye(4), '', None)
    assert move.done
