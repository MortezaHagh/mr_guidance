# if there is a turn after wait: first turn then wait
def reorder(headings, actions):
    for i in range(1, len(actions)-1):
        if actions[i] == 'wait' and actions[i+1] == 'turn':
            actions[i] = "turn"
            actions[i+1] = "wait"
            headings[i] = headings[i+1]
    return headings, actions
