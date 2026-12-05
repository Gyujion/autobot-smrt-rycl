#!/usr/bin/env python3
"""영어 미션 명령을 키워드로 (intent, categories)에 매핑. mission_fsm.py가 INIT에서 명령을 처리하는 방식.

    python3 command.py            # 자가 검증

저장 위치: autobot-smrt-rycl/ros_ws/src/mission/scripts/command.py.
intent: start | stop | none. categories는 start일 때만 사용하며 CATEGORIES의 일부 또는 전체이다.
분류를 명시하지 않은 "clean all", "start"는 모든 분류를 선택한다.
정지 단어가 최우선이며, 부정 표현("don't", "not yet")은 none이다. 시작에는 시작 동사가 필요하다.
start, clean, tidy는 단독으로 가능하지만 다른 동사는 분류 또는 "all" 같은 목적어가 필요하다.
예를 들어 "pick up the cans"는 허용하고 "get me a coffee"는 거절한다.
명령이 소수의 단어로 구성되므로 정확하고 설명 가능한 키워드 방식을 사용하며 VLM은 쓰지 않는다.
VLM은 INSPECT에서 영상의 can / pet / carton / nothing 판별에 사용한다.
"""
import re

CATEGORIES = ('can', 'pet', 'carton')
_CATEGORY = {'can': r'\bcans?\b|\balumin(i)?um\b|\bsoda\b|\bcoke\b|\bbeer\b',
             'pet': r'\bpets?\b|\bbottles?\b|\bplastics?\b',
             'carton': r'\bcartons?\b|\bpaper\b|\bmilk\b|\bjuice boxe?s?\b'}
_ALL = r'\ball\b|\beverything\b|\btrash\b|\bgarbage\b|\brubbish\b|\blitter\b|\brecycl\w*|\bwaste\b|\bjunk\b'
_START_ALONE = r'\b(start|begin|clean|tidy|clear)\b'  # 단독으로 시작 명령이 되는 표현: "start", "clean up"
_START = _START_ALONE + r'|\b(pick|collect|gather|grab|get|fetch|remove|sort|take|bring|go)\b'  # 목적어가 필요한 동사
_STOP = r'\b(stop|halt|pause|freeze|abort|cancel|quit|enough)\b'
_NOT = r"\b(don'?t|do not|never|not yet|nothing)\b"


def parse(text):
    """영어 명령의 (intent, categories)를 반환."""
    t = re.sub(r"\b(can|could) (you|we|i|u|it)\b", ' ', text.lower())  # 캔을 뜻하는 명사가 아니라 가능 여부를 묻는 조동사 "can"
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
    """CONFIRM: "pick up this <asked>?"에 대한 답을 해석.
    반환값: ('yes' | 'no' | 'redirect' | 'none', redirect일 때의 분류).
    redirect = "<다른 분류> first": 현재 물체를 건너뛰고 해당 분류를 먼저 수거."""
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
