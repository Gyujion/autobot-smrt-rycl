#!/usr/bin/env python3
"""English mission orders -> (intent, categories) by keywords: what mission_fsm.py does with an order in INIT.

    python3 command.py            # self-check

Goes to autobot-smrt-rycl: ros_ws/src/mission/scripts/command.py. intent: start | stop | none. categories (start
only): some of CATEGORIES, all of them when the order names none ("clean all", "start"). A stop word wins over
everything, a negation ("don't", "not yet") is none, and a start needs a start verb: some verbs say it alone (start,
clean, tidy), the others need an object (a category or "all": "pick up the cans", but not "get me a coffee").
No VLM here on purpose: the orders are a handful of words, the keywords read them exactly and explainably; the VLM
works in INSPECT (the image -> can / pet / carton / nothing).
"""
import re

CATEGORIES = ('can', 'pet', 'carton')
_CATEGORY = {'can': r'\bcans?\b|\balumin(i)?um\b|\bsoda\b|\bcoke\b|\bbeer\b',
             'pet': r'\bpets?\b|\bbottles?\b|\bplastics?\b',
             'carton': r'\bcartons?\b|\bpaper\b|\bmilk\b|\bjuice boxe?s?\b'}
_ALL = r'\ball\b|\beverything\b|\btrash\b|\bgarbage\b|\brubbish\b|\blitter\b|\brecycl\w*|\bwaste\b|\bjunk\b'
_START_ALONE = r'\b(start|begin|clean|tidy|clear)\b'  # enough on their own: "start", "clean up"
_START = _START_ALONE + r'|\b(pick|collect|gather|grab|get|fetch|remove|sort|take|bring|go)\b'  # need an object
_STOP = r'\b(stop|halt|pause|freeze|abort|cancel|quit|enough)\b'
_NOT = r"\b(don'?t|do not|never|not yet|nothing)\b"


def parse(text):
    """(intent, categories) of an English order."""
    t = re.sub(r"\b(can|could) (you|we|i|u|it)\b", ' ', text.lower())  # the modal "can", not the can
    if re.search(_STOP, t):
        return 'stop', []
    if re.search(_NOT, t):
        return 'none', []
    cats = [c for c in CATEGORIES if re.search(_CATEGORY[c], t)]
    if cats and re.search(_START, t) or re.search(_START, t) and re.search(_ALL, t) or re.search(_START_ALONE, t):
        return 'start', cats or list(CATEGORIES)
    return 'none', []



_YES = r"\b(yes|yeah|yep|ok|okay|sure|go|do it|pick it|take it|correct|right)\b"
_NO = r"\b(no|nope|skip|leave|don'?t|not that|ignore)\b"
_FIRST = r"\b(first|instead|before|rather)\b"


def parse_answer(text, asked):
    """CONFIRM: the answer to "pick up this <asked>?" -> ('yes' | 'no' | 'redirect' | 'none', category for redirect).
    redirect = "<another category> first": skip this one and go for that category next."""
    t = re.sub(r"\b(can|could) (you|we|i|u|it)\b", ' ', text.lower())
    cats = [c for c in CATEGORIES if re.search(_CATEGORY[c], t)]
    other = [c for c in cats if c != asked]
    if other and (re.search(_FIRST, t) or re.search(_NO, t)):
        return 'redirect', other[0]
    if re.search(_NO, t):
        return 'no', ''
    if re.search(_YES, t):
        return 'yes', ''
    return 'none', ''


if __name__ == '__main__':
    ALL = list(CATEGORIES)
    cases = [('Start collecting the recyclables.', 'start', ALL), ('Please pick up only the cans.', 'start', ['can']),
             ('Clean up the plastic bottles and the paper.', 'start', ['pet', 'carton']),
             ('Collect cans and PET bottles', 'start', ['can', 'pet']), ('Stop!', 'stop', []),
             ('Halt the robot now.', 'stop', []), ('What is the weather today?', 'none', []),
             ('go get the paper cups on the floor', 'start', ['carton']),
             ('Could you tidy up all the trash in the arena?', 'start', ALL), ("Don't do anything yet.", 'none', []),
             ('Can you pick up the bottles?', 'start', ['pet']), ('pick up the can', 'start', ['can']),
             ('clean all', 'start', ALL), ('get the milk cartons', 'start', ['carton']), ('start', 'start', ALL),
             ('Get me a coffee', 'none', []), ('Hello robot', 'none', []), ("Don't stop", 'stop', [])]
    for text, intent, cats in cases:
        assert parse(text) == (intent, cats), (text, parse(text))
    answers = [('yes', 'can', ('yes', '')), ('ok, pick it', 'pet', ('yes', '')), ('no', 'can', ('no', '')),
               ('skip it', 'can', ('no', '')), ('get the cans first', 'pet', ('redirect', 'can')),
               ('no, the bottle instead', 'can', ('redirect', 'pet')), ('hmm', 'can', ('none', ''))]
    for text, asked, want in answers:
        assert parse_answer(text, asked) == want, (text, parse_answer(text, asked))
    print(f'command: OK ({len(cases)} orders, {len(answers)} CONFIRM answers)')
