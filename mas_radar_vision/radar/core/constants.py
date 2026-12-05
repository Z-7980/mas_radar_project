"""集中记录识别、地图和裁判通信共用的固定值。

这里定义场地长宽（厘米）、有效车号和比赛中阶段值。
无线包用 hero、inf3 等字段名表示车辆，这里给出字段与车号的对应关系，供 world_state.py 查表。
阵营、相机和串口等现场参数写在 configs/radar.yaml。
"""

# ===== 场地尺寸 =====
# 场地坐标以厘米表达，显示层按底图宽高换算到像素。
FIELD_WIDTH_CM  = 2800          # 场地长边
FIELD_HEIGHT_CM = 1500         # 场地短边

# ===== 参赛车号 =====
# 雷达坐标只使用重装 1、步兵 3/4、哨兵 7，红蓝各四个位置槽。
ROBOT_NUMBERS = (1, 3, 4, 7)
ROBOT_IDS     = ('R1', 'R3', 'R4', 'R7', 'B1', 'B3', 'B4', 'B7')

# ===== 无线位置字段映射 =====
# 0x0A01 的解码字段名由 B 机定义，这里映射到雷达内部编号。
RADIO_POSITION_IDS = {'Heavy': 1, 'inf3': 3, 'inf4': 4, 'sentry': 7}

# ===== 比赛阶段 =====
MATCH_ACTIVE = 4               # 0x0001 的比赛中阶段


def opponent_team(team):
    if team == 'R':
        return 'B'
    return 'R'
