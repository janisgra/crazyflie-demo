from cfdemo.keys import split_keys


def test_plain_keys_pass_through():
    assert split_keys('wasd 19\r') == list('wasd 19\r')


def test_arrow_function_and_alt_keys_are_dropped():
    # Up, Ctrl+Right, F1 (SS3), F5, Alt+w
    assert split_keys('\x1b[A\x1b[1;5C\x1bOP\x1b[15~\x1bww') == ['w']


def test_lone_escape_is_kept():
    assert split_keys('\x1b') == ['\x1b']
    assert split_keys('\x1b\x1b') == ['\x1b', '\x1b']
