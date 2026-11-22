# 自动测试与手动演示：简明指南

## 1. 编译

从项目根目录执行（需要 C++17 编译器、CMake 3.8+、OpenCV、Eigen3、OSQP、OsqpEigen）：

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

Python 自动测试和报告只使用标准库；原始轨迹窗口回放另需 `cv2`、NumPy 和桌面显示环境。

## 2. 自动测试

```bash
python3 scripts/run_benchmark.py
```

默认只运行 1000 组随机起终点规划，全程不打开窗口，不附加固定点、动力学或指定速度示例。
`--count N` 就执行 N 例，编号从 1 开始。种子按照原 TDT 的 `time(nullptr)` 方式选择并保存。

```bash
# 快速测试或明确指定种子
python3 scripts/run_benchmark.py --count 100 --seed 42

# 指定结果目录；目录必须尚不存在
python3 scripts/run_benchmark.py --count 1000 --output-dir benchmark-results/my-run

# 成功和失败各保存最慢的 3 张路径图片；设为 0 则关闭图片保存
python3 scripts/run_benchmark.py --count 100 --slow-images 3

# 更换地图，只需指定图片和分辨率，不需要配置文件或修改源码
python3 scripts/run_benchmark.py --map images/inside_map.png --resolution 0.05 --count 1000
```

地图尺寸自动读取。随机点从所有非零自由像素中均匀抽取，起终点不同，允许跨连通区域；
取自由栅格中心，不沿用写死的 28×15 米范围。分辨率默认 0.05 米/像素，普通图片无法推断真实比例。
无论是否传入 `--map`，新压力测试都只运行随机规划。兼容 `--suite random`；
`--suite existing` 会被拒绝，旧固定示例请运行 `./build/play --suite existing` 手动演示。
直接执行 C++ 的 `./build/play --mode batch --count N` 同样只生成 N 组随机起终点，
新批处理不能选择 `--suite existing`；传入 `--inputs` 时保留历史样例，不受此限制。

可用参数还包括 `--executable build/play`、`--max-iterations 6`、`--time-limit 10`、
`--max-speed 3`、`--max-acc 1`。速度和加速度只用于普通规划时间分配，不是曲线硬上限；
历史指定速度示例沿用自己的 8、2 时间分配参数。历史模式不允许覆盖这些参数。

## 3. 查看报告

终端会显示新结果目录，默认在 `benchmark-results/<UTC时间戳>/`。

| 文件 | 用途 |
| --- | --- |
| `summary.md` | 测试概况、成功／失败各一张阶段耗时表、中文失败原因；不再重复测试组 |
| `results.csv` | 每例结果、失败原因、总耗时、阶段耗时、碰撞数量与 OSQP 状态 |
| `inputs.json` | 自动生成的完整输入、种子与参数快照，复现时直接读取，不需要手工编辑 |
| `records.jsonl` | 全部样例的前端路径、候选轨迹、区域及动力学采样值，每行一个 JSON 对象，以 `case_id` 标识 |
| `manifest.json` | `format_version: 2`、地图／输入／程序校验值、依赖信息、运行状态、完成信息及慢样例图片索引 |
| `map.png` | 原地图字节副本；原地图移动或删除后仍可复现 |
| `slowest/success/case_编号.png` | 最慢的有路径成功样例，默认最多 5 张，包含地图背景和路径 |
| `slowest/failure/case_编号.png` | 最慢的有路径失败样例，默认最多 5 张，包含地图背景和路径 |

正常运行或重跑结束后保留上述 6 个核心文件，另存成功、失败各最多 N 张路径图片；全部原始轨迹仍然保存。
终端实时显示日志，不保存 `run.log`。新运行不再记录进程、报告生成或整批墙钟耗时，运行时间戳仍保留。
不再生成 `cases/` 及辅助 CSV 表，也不提供辅助 CSV 导出参数；统计集中在 `summary.md`，逐例分析使用 `results.csv`。
`completion.json` 仅供 C++ 与 Python 临时交接，完成信息原子保存到 `manifest.json` 后删除；重跑输入副本在临时目录中使用并清理。
直接运行 C++ 并指定 `--output` 时没有 Python 汇总步骤，因此仍保留 `completion.json`，不会生成 Markdown 报告和运行清单。

无 `format_version` 的历史目录继续读取 `cases/<编号>.json`，支持汇总、重跑和原始轨迹回放。
重新汇总只更新报告和必要元信息，不迁移历史轨迹、不删除已有文件，也不会再生成辅助 CSV。

阶段与单次总耗时单位均为 **ms**，由 C++ 单调时钟记录。新单例总耗时为原规划初始化至验证的耗时减去初始化耗时，
不含读图、绘图、等待按键和结果写盘；各阶段之外的少量编排开销也包含在总耗时中。
底层算法自身的内部诊断开销仍包含在对应调用内。路径图片的绘制和保存不计入算法耗时。
未执行阶段为空，不作为零值参与平均；P95 使用排序后的最近秩。
新输入和清单使用 `timing_version: 2`，初始化仍独立记录。历史缺少该标记时沿用包含初始化的原始总耗时，
报告注明历史口径，不修改旧数值；重新执行历史输入时采用新口径，回放仍显示当次原始耗时。

Python 和 C++ 均支持 `--slow-images N`，默认每组 `5` 张（合计最多 10 张），`0` 全部关闭，负数被拒绝；C++ 需要同时指定 `--output` 才保存图片。
成功和失败各自按新 `total_ms` 从大到小排序，同耗时按编号升序；前端路径或优化轨迹至少包含两个有效点才入选，
无路径样例仍参与失败耗时统计，图片跳过，不足 N 例时按实际数量保存。有前端路径但优化失败的样例也可能入选。
图片标明编号、PASS／FAIL、原因和毫秒耗时；绿线为前端路径，红线为优化轨迹，绿色起点、蓝色终点及走廊。
报告分别提供两组图片链接，`manifest.json` 的 `slow_image_count` 保存每组数量，`slow_images` 保存组内排名、编号、`passed` 布尔值、耗时和相对路径。
新清单使用 `image_selection_version: 2`；历史缺少该标记时继续读取原共同排名及 `slowest/case_编号.png`，不补图或迁移。

报告包含：

- **测试概况**：状态、地图、种子、计划／完成数量、成功数、失败数和成功率；尚无结果时成功率显示为 `—`。
- **成功样例阶段耗时**、**失败样例阶段耗时**：根据最终 `passed` 状态分组，各列初始化、代价地图、路径搜索、路径化简、轨迹优化、结果验证、单例总耗时，每阶段一行，展示次数、累计、平均、P95 和最大耗时；阶段未执行或组内没有样例时次数为 0、耗时为 `—`。
- **失败原因**：按中文原因统计次数；后端错误、求解状态和两个外层限制标志继续保存在 `results.csv` 中。

不再显示 `all`、`ordinary_all`、`random/OSQPCorridor` 等重复分组或总体阶段表。
两组共同覆盖全部已完成样例；成功率及失败统计包含前端无路样例。C++ 终端汇总也按成功、失败分别显示。
历史混合测试重新汇总时标注“历史混合测试，包含非随机示例”，统计所选的全部历史样例，不过滤固定点或其他示例。

主要失败原因：

- `frontend_failure`：前端未到达终点，后端未执行。
- `iteration_limit`：外层轮数耗尽，仍有碰撞。
- `time_limit`：一轮完成后发现外层累计超时，仍有碰撞。
- `backend_failure`：后端失败，查看 `backend_failure` 详情与 `osqp_axis/status/error`。
- `sampling_failure`、`input_invalid`、`validation_failure`：采样、输入或最终验证未通过。

两个外层限制可能同时达到，分别查看 `iteration_limit_reached` 和 `time_limit_reached`。
`iterations` 是已完成采样检查的外层轮数，不是 OSQP 内部迭代数。
`collision_segments` 是最后完成检查时碰撞的多项式分段数，`collision_lines` 是对返回轨迹复查的碰撞连线数。
后续求解失败时可能保留前一轮轨迹。`osqp_status=-1` 表示没有可用状态，轴 0/1 为 X/Y，
最后一个轴的状态不代表整条曲线通过。OSQP 1.x 状态 7/8 为内部迭代上限／内部超时。
当前依赖中的内层 0.1 秒 setter 问题没有修复。

## 4. 手动演示与任意历史复现

原来的启动方式继续有效，默认地图路径不再依赖当前运行目录：

```bash
cd build
./play
```

任意按键进入下一例，Q／Esc 或关闭窗口退出。可以通过命令行减少数量或换图：

```bash
./build/play --count 10
./build/play --map images/inside_map.png --resolution 0.05 --count 10
```

**重新执行历史输入**（打开演示窗口；目录可以是任意一次历史运行）：

```bash
python3 scripts/run_benchmark.py --rerun benchmark-results/my-run
python3 scripts/run_benchmark.py --rerun benchmark-results/my-run --case-id 25
python3 scripts/run_benchmark.py --rerun benchmark-results/my-run --from-case 25 --failed-only
```

读取历史地图、参数和精确起终点；种子也保留在新记录中。重跑生成新目录，不覆盖原记录。
加 `--headless` 可无窗口重跑。新随机压力测试编号从 1 开始。
旧版混合测试仍保留原编号：1 是动力学示例，2～3 是速度示例，4～9 是固定普通规划，10 起是随机规划。
历史重跑和回放不会自动删除这些非随机示例。

**直接查看当次保存的轨迹**（不执行算法，显示原始耗时）：

```bash
python3 scripts/run_benchmark.py --replay benchmark-results/my-run --case-id 25
python3 scripts/run_benchmark.py --replay benchmark-results/my-run --failed-only
```

同种子和生成参数可以重新生成相同输入，但不同机器／标准库的随机分布实现不保证一致，
所以历史重跑优先读取保存的精确输入。不同运行的耗时会波动，触及时间限制时最终结果也可能变化；
直接回放保存轨迹可准确查看原始结果。程序版本变化会提示，地图或输入快照校验失败则拒绝复现。

注意：所有轨迹和复现输入使用内部 **X向右、Y向下、单位米** 坐标。
如需转换外部 Y 坐标，沿用 `(H-1)*resolution-y_internal` 翻转约定；随机点位于栅格中心，
底行转换后可能出现半格负值，不应通过旧版整数翻转函数再次转换。历史模式直接读取内部坐标。

## 5. 中断与常见问题

- Ctrl+C 会终止子进程并保存已完成样例的报告，运行状态为 `interrupted`；同时保留已完成写盘的慢例图片，清理未完成的临时图片。
- 集中轨迹逐例写入并刷新，再提交对应结果行；最后一条未写完的 JSONL 可以忽略，已完成样例仍可读取。
- 重复编号、中间损坏或结果缺少对应轨迹会明确报错；重新汇总时标记为 `incomplete` 并返回非零，不会静默当作完整结果。
- 手动退出状态为 `stopped`，不能当作完整批量结果。
- 基准正常执行完成即返回 0，存在规划失败不影响该退出码；配置／程序异常或记录不完整返回非零。
- 图片保存失败会保留测试数据并继续执行其余样例，最终返回非零，报告及 `manifest.json` 的 `image_error` 记录错误。
- 报告可以重新生成：`python3 scripts/run_benchmark.py --summarize benchmark-results/my-run`。
- 出现“可执行文件不存在”时先编译；相对图片路径相对于启动目录，建议从项目根目录运行脚本。
- 无桌面环境使用自动测试或 `--rerun ... --headless`；窗口演示需要可用的桌面显示环境。
