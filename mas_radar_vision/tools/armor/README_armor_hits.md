# 装甲受击采集与本地回放

算法学习见 [Markdown 算法讲解](../../radar/decision/fortify_algorithm.md) 和 [离线交互图解](../../radar/decision/fortify_algorithm.html)。

在 Linux 的 `mas_radar_vision` 目录执行以下命令。采集依赖项目已有的 pyserial，回放依赖 NumPy。

## 采集

```bash
python3 -m serial.tools.list_ports
python3 -m tools.armor.record_armor_hits \
  --port /dev/ttyUSB0 --trial spin_01 --batch burst_01 \
  --target sentry_A --shooter robot_A_v1 --motion rotating --fire-mode burst
```

默认 115200、8N1，Ctrl+C 结束。每次运行在 `logs/armor_hits/` 创建独立目录。

- `session.json` 保存人工记录的实验条件。
- `raw_chunks.csv` 保存所有原始接收字节与电脑接收时间。
- `hits.csv` 保存通过 CRC 校验的 0x0206，含命中序号、装甲 ID、原因和毫米坐标。

目前支持电控透传完整裁判帧。重新封包的格式待电控确定后适配。
每次运行对应一个标注批次。连续采集多梭时可填 `--batch continuous`，根据同步录像补充边界。
运动状态、设备名和批次标签用于实验分析，回放决策只使用时间、落点与伤害权重。

## 回放

以下数值仅用于说明调用方式，100×80 mm 和 15 mm 半径都是示例条件。
正式实验须填写已核实的有效板面尺寸和明确指定的模拟半径。

```bash
python3 -m tools.armor.replay_armor_hits \
  --input logs/armor_hits/本次目录/hits.csv \
  --prior logs/armor_hits/独立实验目录/hits.csv \
  --width-mm 100 --height-mm 80 --radius-mm 15 \
  --eligible-at 60 --match-offset 60
```

`--prior` 可以列出多个独立实验文件，省略它可以验证仅用实战数据的方案。
一次回放输入对应一个连续实验或模拟小局。各次实验的时钟分别从零开始，应分别回放。
用一套未参与先验构建和参数选择的机器人配置进行最终验证，避免把验证数据加入实验先验。

### 规则环境

- 每满 60 秒获得一次加固机会，模拟时间为 `elapsed_s + match-offset`。
- `eligible-at` 显式指定己方累计命中资格生效时刻，受击样本数不会触发该资格。
- `radius-mm` 指定固定半径，也可改用 `radius-schedule` 提供含 `time_s,radius_mm` 的 CSV。首行时间为 0，后续严格递增。
- `apply-delay` 指定请求生效延迟，默认 0。同一接收时刻的命中使用此前已生效的圆，当前请求从后续时刻起计分。
- 首次开启要求预测覆盖率大于 `0.5 + min-gain`，换点要求覆盖比例提高超过 `min-gain`。
- `min-live-weight` 是本地实验的最低观测权重条件，和规则中的己方命中资格分别计算。

### 概率模型

板面使用网格统计。近期实战权重按实际时间指数衰减，实验先验按照后续观测的预测评分调整权重。
先验与实战持续冲突时会降权；空闲时不会因实战样本老化而提高已失配先验的占比。
先验评分是工程融合系数，不能作为独立样本的置信概率。连发相关性需通过整批留出回放评估。

默认使用网格统计。将同一条命令再运行一次并加上 `--kde-mm 7 3`，可比较分箱高斯 KDE。
两个数分别是横向、竖向核宽的示例值，单位 mm。每格的核在板面内归一化，保留靠近板边的样本权重。
核宽在调参数据上选择，最终效果用此前留出的配置验证。

默认网格间距 5 mm、半衰期 30 s、先验权重 5、评分更新速率 0.1、最低实战权重 5、覆盖增益门槛 0.05，
均为启动实验的暂定参数。全部参数会保存进结果，后续用独立数据标定。
候选搜索以格中心近似概率位置，逐发计分使用原始坐标。应对照更细网格检查近似误差。

### 伤害与时序

回放每次先根据过去数据预测，用当时已生效的圆给本组命中计分，再更新模型。
接收时间存在转发延迟，最终实机验证需要对齐服务器生效时间与命中时间。

默认每发基础伤害为 1，输出为归一化伤害单位。可用 `--base-damage` 指定统一值，
或在输入 CSV 增加 `base_damage` 列逐发提供。该值表示乘装甲倍率之前、已考虑其他增益的伤害。
单发伤害数据在该发计分后才进入后续预测。

默认状态倍率为 1，圆内为 0.5，圆外为 1.5。累计收益是同一命中序列下的规则估计，
尚未包含回血、战亡截断或对手因加固而改变行为产生的影响。
重复候选默认剔除并统计，可用 `--duplicates keep` 对照。非弹丸报文、越界坐标分别统计，
非法数值和时钟倒退直接报告原始文件行号。

## 输出与验证

`logs/armor_replay/` 每次生成独立目录。

- `trace.csv` 保存逐发预测、当前圆心、请求状态、权重及减伤量。
- `summary.json` 保存累计伤害、机会消耗、额外受伤次数、剔除统计和模拟参数。

### 比较网格和 KDE

先根据板面坐标指定一组评价圆，保存为 `eval_circles.csv`。例如，对 100×80 mm 的示例板面：

```csv
name,x_mm,y_mm,radius_mm
center,50,40,15
left,25,40,15
right,75,40,15
```

网格和 KDE 都使用同一份回放数据、实验先验和 `--eval-circles eval_circles.csv`。
在测试数据开始回放前就固定圆参数。预测用当时的历史数据，实际入圆用本组原始落点。
`fixed_circle_scores` 报告每个圆的 Brier 分数和实际伤害覆盖率。
`fixed_circle_brier_score` 对各圆分数等权平均，每个圆内按基础伤害给误差加权，越小越好。

策略表现看 `saved_damage`、`requests`、`mean_circle_search_ms`。
`coverage_brier_score` 针对模型每轮自行选出的候选圆，用于观察这套策略的预测表现。

### 批次与请求统计

`batch_ess` 是已标注批次的衰减权重算出的有效批次数，`observation_age_s` 是距上次有效接收的秒数。
若有录像标注，同一个回放文件内给每个独立批次使用不同的 `batch` 值。
空白、`unknown` 和 `continuous` 的记录仍用于回放，单独计入 `unlabeled_hits`。
整段没有可用批次标注时，有效批次数留空。两项统计用于离线诊断。

同一时间的多条命中会重复显示同一决策状态。请求数以 `requests` 累计值为准。
`pending_at_end` 表示最后一次请求还没有遇到可用于确认生效的后续接收时刻。
`extra_damage_hits` 统计策略比默认多受伤的命中次数。

```bash
python3 -m unittest discover -s tools/armor/tests
```

当前新模型的运行入口为本地回放工具。主程序的受击采集与加固确认接口仍待最终转发格式和实机联调落实。
