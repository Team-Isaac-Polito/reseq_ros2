from pathlib import Path

import pytest

DATA = Path(__file__).parent / 'data'


@pytest.fixture(scope='session')
def urdf_text():
    return (DATA / 'arm_chain.urdf').read_text()


@pytest.fixture(scope='session')
def arm(urdf_text):
    from reseq_arm_autonomy.arm_model import ArmModel

    return ArmModel(urdf_text)
