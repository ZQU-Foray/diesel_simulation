# scan_mode — Livox Mid-360 角度表

本包 [`mid360.csv.gz`](mid360.csv.gz) 是 [Livox-SDK/livox_laser_simulation](https://github.com/Livox-SDK/livox_laser_simulation) 的 `scan_mode/mid360.csv` 的 gzip 副本（原始约 17 MB → 约 6.5 MB；解压后逐字节一致）。来源为 **Mid-360**，不是已获证实的 Mid-360S 扫描表。

| 表内/仿真量 | 含义 |
|---|---|
| `Time/s,Azimuth/deg,Zenith/deg` | 表头；共 **800000 点**，`elevation = 90 - zenith`，约 −7.21°…+52.16°，与 Mid-360 标称 −7°…+52° 视场吻合 |
| 每四点一组 | 四发射器，`line = i % 4`（与 point_lio `scan_line: 4` 对应）；方位快速回绕、俯仰慢漂，形成非重复**方向图案** |
| 200k 方向/s、20000 方向/帧 | 全表 **4 s = 40 帧**（10 Hz）后索引回绕；这些是表采样速率，不保证环境每方向均有有效回波 |

[`LivoxMid360System`](../src/livox_mid360_system.cpp) 用 zlib 将 gzip 解压到内存，交 [`PatternTable::LoadCsv(istream)`](../src/pattern.cpp) 解析，不落临时文件；压缩表避免直接提交 17 MB CSV。插件用 GpuRays 同一位姿的帧快照网格按表方向插值采样，按标称 200k/s 合成逐点 `offset_time`：**方向非重复不等于物理上每个点在不同时刻/位姿实时扫掠**，帧内运动畸变没有物理仿真，实际时序与性能须另行验收（见仓根 [`decision.md`](../../../decision.md) D32、D38）。

> Livox 官方表未给出 Mid-360S pattern，也未说明两型号是否一致。本仿真仅按 Mid-360 表实现；若 Mid-360S 实测角度图案不同，须另行验证和替换，不得把此表当作 Mid-360S 已验证数据。
