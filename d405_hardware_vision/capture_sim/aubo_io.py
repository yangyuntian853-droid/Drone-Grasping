"""Standard AUBO outputs wired to the two suction valves."""

SUCTION_OUTPUTS = {0: "DO00", 1: "DO01"}


def suction_output_states(mask):
    if type(mask) is not int or not 0 <= mask < 2**32:
        raise ValueError("控制柜返回的标准数字输出状态无效。")
    return {name: bool(mask & (1 << index)) for index, name in SUCTION_OUTPUTS.items()}
