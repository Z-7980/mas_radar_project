"""从实验和近期受击记录估计板面伤害分布，并搜索加固圆心。

ArmorHitModel 由 tools/armor/replay_armor_hits.py 调用，负责实验先验、时间衰减和圆覆盖搜索。
模型只接收板面毫米坐标、时间与伤害权重。运动状态等实验标签不进入推算。
网格概率代表命中条件下的伤害占比。各格用中心点近似，回放计分使用原始坐标。

当前模型通过离线回放验证。接入主程序需要裁判受击数据、资格条件和生效状态，
这些信息由正式比赛的通信链路提供。
"""

import math

import numpy as np


class ArmorHitModel:
    """把实验与近期受击记录融合成概率图，输出圆内预计伤害比例。

    prior_mass 表示实验先验的初始权重，half_life 表示实战记录的半衰期（秒）。
    learning_rate 控制先验适用性调整速度。这些都是待回放标定的工程参数。
    prior_trust 是预测评分产生的权重系数，不是经过校准的置信概率。
    prior_strength 是实验图当前参与融合的有效权重，由衰减与批次评分共同更新。
    """

    def __init__(self, width, height, grid, half_life, prior_mass, learning_rate, bandwidth=None):
        # ===== 1. 建立板面网格与合法候选圆心 =====
        values = (width, height, grid, half_life, prior_mass, learning_rate)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("模型参数必须是有限数值")
        if min(width, height, grid, half_life) <= 0 or min(prior_mass, learning_rate) < 0:
            raise ValueError("尺寸、网格、半衰期须为正数，先验权重和学习率不能为负")
        if grid > min(width, height):
            raise ValueError("网格间距不能超过板面宽高")
        self.width         = width
        self.height        = height
        self.half_life     = half_life
        self.prior_mass    = prior_mass
        self.learning_rate = learning_rate

        # ==== 1-1. 网格边界、中心点和概率图。网格边界包含板面边缘，中心点用于圆覆盖搜索。====
        self.x_edges   = np.append(np.arange(0, width, grid), width)
        self.y_edges   = np.append(np.arange(0, height, grid), height)
        x_centers      = (self.x_edges[:-1] + self.x_edges[1:]) / 2
        y_centers      = (self.y_edges[:-1] + self.y_edges[1:]) / 2
        self.x, self.y = np.meshgrid(x_centers, y_centers)
        self.live      = np.zeros(self.x.shape)
        self.prior     = np.zeros(self.x.shape)

        # ===== 2. 按需准备 KDE。观测先入格，再从格中心向周围分配概率 =====
        self.kernels = None
        if bandwidth is not None:
            sigma_x, sigma_y = bandwidth
            if any(not math.isfinite(sigma) or sigma <= 0 for sigma in bandwidth):
                raise ValueError("KDE 核宽须为正的有限数值")
            kernel_x = self._axis_kernel(self.x_edges, x_centers, sigma_x)
            kernel_y = self._axis_kernel(self.y_edges, y_centers, sigma_y)
            self.kernels = (kernel_x, kernel_y)

        # 边缘格可能比内部格窄，均匀背景按实际面积分配。
        areas = np.outer(np.diff(self.y_edges), np.diff(self.x_edges))
        self.uniform = areas / areas.sum()
        self.now = None
        self.log_prior_trust = 0.0
        self.prior_strength = float(prior_mass)

    @staticmethod
    def _axis_kernel(edges, centers, sigma):
        """每一列表示一个来源格的权重如何分给同轴的所有目标格。"""
        kernel = np.empty((len(centers), len(centers)))
        for column, center in enumerate(centers):
            # 相邻格边界处的高斯累积值之差，等于落在该格内的质量。
            cumulative = [math.erf(((edge - center) / sigma) / math.sqrt(2)) for edge in edges]
            weights = np.diff(cumulative)
            # 只在板面内归一化，边缘样本与中央样本保留相同总权重。
            kernel[:, column] = weights / weights.sum()
        return kernel

    def _smooth_counts(self, counts):
        """启用 KDE 时依次分配横、竖两个方向的权重。"""
        if self.kernels is None:
            return counts
        kernel_x, kernel_y = self.kernels
        return kernel_y @ counts @ kernel_x.T

    def cell(self, x, y):
        """返回观测所在格。板面边界属于最外层格，越界观测由调用者记录。"""
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("落点必须是有限数值")
        if not 0 <= x <= self.width or not 0 <= y <= self.height:
            raise ValueError("落点超出指定板面")
        column = min(int(np.searchsorted(self.x_edges, x, side="right")) - 1, self.x.shape[1] - 1)
        row    = min(int(np.searchsorted(self.y_edges, y, side="right")) - 1, self.x.shape[0] - 1)
        return row, column

    def add_prior(self, x, y, weight=1.0):
        """加载独立实验集。测试集的后续观测只能通过 observe() 进入。"""
        if not math.isfinite(weight) or weight <= 0:
            raise ValueError("伤害权重须为正的有限数值")
        self.prior[self.cell(x, y)] += weight

    def advance(self, now):
        """按实际经过的秒数衰减实战权重，空闲期间保持已学到的先验适用性。"""
        if not math.isfinite(now) or now < 0:
            raise ValueError("时间须为非负有限数值")
        if self.now is not None:
            if now < self.now:
                raise ValueError("回放时间不能倒退")
            factor = 2 ** (-(now - self.now) / self.half_life)
            self.live *= factor
            # 已降权的先验与近期图一起老化，保留此前的信任评分。
            if self.log_prior_trust < 0 or self.prior_strength < self.prior_mass:
                self.prior_strength *= factor
        self.now = now

    def distribution(self):
        """返回融合概率图、实验占比和近期观测权重。额外保留一份均匀背景权重。"""
        live_mass = float(self.live.sum())
        prior_strength = 0.0
        prior_probability = self.uniform
        prior_total = self.prior.sum()
        if prior_total > 0:
            # 一份均匀背景使实验未覆盖的格仍有正概率。
            prior_probability = (self._smooth_counts(self.prior) + self.uniform) / (prior_total + 1)
            prior_strength = self.prior_strength
        total = live_mass + prior_strength + 1
        probability = (self._smooth_counts(self.live) + prior_strength * prior_probability + self.uniform) / total
        return probability, prior_strength / total, live_mass

    def observe(self, observations):
        """接收同一时刻的一组 (x, y, 伤害权重)，先评分旧模型，再加入新观测。

        先验适用性用先验与实战模型的平均对数预测分数差更新。
        同一接收时刻的观测共同评分，避免读取块的拆分顺序影响判断。
        连发相关性通过完整批次留出评估，分数不作为独立样本的置信区间。
        """
        # ===== 1. 验证整组数据，准备评分前的分布 =====
        samples = []
        for x, y, weight in observations:
            if not math.isfinite(weight) or weight <= 0:
                raise ValueError("伤害权重须为正的有限数值")
            samples.append((self.cell(x, y), weight))
        if not samples:
            return
        prior_total = self.prior.sum()
        live_total  = self.live.sum()
        if prior_total > 0 and live_total > 0:
            prior_probability = (self._smooth_counts(self.prior) + self.uniform) / (prior_total + 1)
            live_probability = (self._smooth_counts(self.live) + self.uniform) / (live_total + 1)
            score = 0.0
            total_weight = 0.0
            for cell, weight in samples:
                score += weight * math.log(prior_probability[cell] / live_probability[cell])
                total_weight += weight
            # 0 是初始信任上限，-60 是对数信任的计算下限。
            change = self.learning_rate * score / total_weight
            self.log_prior_trust = max(-60.0, min(0.0, self.log_prior_trust + change))
            trust_cap = self.prior_mass * math.exp(self.log_prior_trust)
            # 只有支持先验的证据才恢复权重，恢复量以衰减后的权重为基数。
            if change > 0 and 0 < self.prior_strength < trust_cap:
                log_recovered = math.log(self.prior_strength) + change
                # 先在对数空间判断上限，避免对很大的正评分直接取指数。
                if log_recovered < math.log(trust_cap):
                    self.prior_strength = math.exp(log_recovered)
                else:
                    self.prior_strength = trust_cap
            else:
                self.prior_strength = min(self.prior_strength, trust_cap)

        # ===== 2. 将当前观测写入实战统计 =====
        for cell, weight in samples:
            self.live[cell] += weight

    def coverage(self, probability, center, radius):
        """在指定半径内累加网格概率。圆外板面以外的空间没有概率质量。"""
        distances = (self.x - center[0]) ** 2 + (self.y - center[1]) ** 2
        return float(probability[distances <= radius * radius].sum())

    def best_circle(self, radius, current=None, *, prediction=None):
        """搜索覆盖最大的圆。回放可传入已计算的预测结果，供固定圆评价共用。"""
        if not math.isfinite(radius) or radius <= 0:
            raise ValueError("半径须为正的有限数值")
        if prediction is None:
            prediction = self.distribution()
        probability, prior_share, live_mass = prediction
        center = (self.width / 2, self.height / 2)
        if current is not None:
            center = current
        best = self.coverage(probability, center, radius)
        for y in self.y_edges:
            for x in self.x_edges:
                coverage = self.coverage(probability, (x, y), radius)
                if coverage > best + 1e-12:
                    center = (float(x), float(y))
                    best = coverage
        old = 0.0
        if current is not None:
            old = self.coverage(probability, current, radius)
        return center, best, old, prior_share, live_mass
