import pytest

from reseq_arm_autonomy.client import BUSY_TEXT, call_with_retry


def make_sender(answers):
    calls = []

    def send(tool, arguments, timeout):
        calls.append(tool)
        answer = answers[len(calls) - 1]
        if isinstance(answer, Exception):
            raise answer
        return answer

    return send, calls


def test_a_busy_reply_is_retried_and_then_succeeds():
    send, calls = make_sender([RuntimeError(f'x {BUSY_TEXT}'), {'ok': True}])
    assert call_with_retry(send, 'stop', {}, 5, pause_s=0.0) == {'ok': True}
    assert len(calls) == 2


def test_other_errors_are_not_retried():
    send, calls = make_sender([RuntimeError('Unknown tool')])
    with pytest.raises(RuntimeError):
        call_with_retry(send, 'nope', {}, 5, pause_s=0.0)
    assert len(calls) == 1


def test_a_tool_that_stays_busy_gives_up_with_the_error():
    busy = RuntimeError(BUSY_TEXT)
    send, calls = make_sender([busy, busy, busy])
    with pytest.raises(RuntimeError):
        call_with_retry(send, 'stop', {}, 5, tries=3, pause_s=0.0)
    assert len(calls) == 3
