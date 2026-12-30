# RM65-Apple-Gripper

面向 **睿尔曼 RM65-6FB** 机械臂的 3D 打印闭环步进电机平行双指苹果采摘夹爪（适配 Ø80 mm 主力苹果与可快换通用直指）。仓库仅保留最终定型的两个并列版本：**双轨版 [`V4_DualRail/`](./V4_DualRail/)** 与 **单轨紧缩版 [`V4_SingleRail/`](./V4_SingleRail/)**，均提供可切片水密 STL（1–8 编号 + 紧配小齿轮备件）、1:1 毫米 PBR GLB 装配体、参数化建模源码与淘宝采购清单。

---

## 双轨版 vs 单轨版对比

| 项目 | [`V4_DualRail/`](./V4_DualRail/)（错位双轨版） | [`V4_SingleRail/`](./V4_SingleRail/)（中央单轨紧缩版） |
|---|---|---|
| **定位** | 抗偏载刚度最高，双轨对称承托 | 更轻更矮、零件与紧固件更精简、全封闭顶盖 |
| **导轨与滑块** | 2× 120 mm 440C MGN9 + 2× MGN9C（中心距 32 mm） | 1× 120 mm 440C MGN9 + 2× MGN9C（中央单轨） |
| **步进电机轴长** | 42-40 + X42S_V2.0B（**22.5 mm 标准长轴**） | 42-40 + X42S_V2.0B（**10 mm 短轴版**，含 Ø22×2 凸台） |
| **齿轮箱外形** | 57.0 × 132.0 mm | **57.0 × 126.0 mm**（侧壁 7.40 mm，腔壁 ±21.10 mm 笔直） |
| **苹果 TCP / 总高** | TCP Z = 138.5 mm / 总高 162.5 mm | **TCP Z = 134.0 mm / 总高 158.0 mm** |
| **总行程 / 开口** | 66.4 mm（弧指 38.8–105.2 / 直指 0.4–66.8 mm） | 59.2 mm（弧指 44.4–103.6 / 直指 0.4–59.6 mm） |
| **实心榫 / 顶盖** | 8.2 × 10.0 mm 三面齐平榫；平盖 Ø6.6 中心通孔 | **8.7 × 10.0 mm 三面齐平榫**；10 mm 顶盖，轨下实厚 3.90 mm，四角封闭 |
| **法兰定位** | 4 个 Ø7.6 套环，M4×55 拉杆 | 2 个 Ø4 定位销，M4×10 锁入机身底部嵌件 |
| **指根宽 / 直指夹持面** | 23 mm / 23 × 30 mm | 21 mm / 21 × 30 mm |
| **紧固件** | 5 种 304 螺钉共 32 颗，六角螺母 14 个 | **4 种 304 螺钉共 30 颗，嘉立创热熔黄铜嵌件 12 个，六角螺母 0 个** |
| **文档与清单** | [装配说明](./V4_DualRail/装配与采购说明_V4.md) · [采购清单](./V4_DualRail/淘宝采购清单_V4.md) · [CSV](./V4_DualRail/淘宝采购清单_V4.csv) | [装配说明](./V4_SingleRail/装配与采购说明_V4单轨.md) · [采购清单](./V4_SingleRail/淘宝采购清单_V4单轨.md) · [CSV](./V4_SingleRail/淘宝采购清单_V4单轨.csv) |
| **3D 装配体（GLB）** | [苹果弧指](./V4_DualRail/rm65_apple_gripper_v4_assembly.glb) · [通用直指](./V4_DualRail/rm65_general_gripper_v4_assembly.glb) | [苹果弧指](./V4_SingleRail/rm65_apple_gripper_v4_single_assembly.glb) · [通用直指](./V4_SingleRail/rm65_general_gripper_v4_single_assembly.glb) |

---

## 核心硬约束（双版本通用）

- **法兰接口**：RM65-6FB 官方 Ø49.0 mm 分度圆 6×M4（0°/60°/120°/180°/240°/300°），中心孔 Ø16 mm；两版定位结构不同，须使用各自目录的 `1_rm65_flange_base.stl`。
- **D435 腕部相机避让**：相机位于 `-X` 侧 `X ≤ -41.9 mm`，主体宽 57.0 mm，与 RM65-6FB Ø57 mm 腕部齐平，沿 X 全高最小净空 13.40 mm。
- **快换夹指**：对应版本的指根插入 6 号桥板杯座，每指仅需 1 颗 M4×30 横栓即可在 `7 号苹果弧指（R42.5）` 与 `8 号通用直指` 间切换，无需开箱或拆滑块螺钉。
- **传动与指力**：`m = 1.25 / Z = 14` 渐开线小齿轮（分度圆半径 8.75 mm）驱动对称直齿条；配 0.43 N·m 闭环步进时单指理论保持力约 24.6 N、动态可用约 19.7 N。
- **嘉立创 PA12 尼龙容差**：按 ±0.3 mm / 0.4% 评估时需试配。单轨版下单前请核对[嵌件安装平面和孔位图](./V4_SingleRail/装配与采购说明_V4单轨.md)。两版均提供 `3_pinion_gear_m125_z14_tight_d515.stl` 紧配小齿轮备件。

---

## 预览图

### 单轨紧缩版（[`V4_SingleRail/`](./V4_SingleRail/)）

![V4 单轨编号爆炸视图](./V4_SingleRail/rm65_v4_single_exploded_numbered.png)

![V4 单轨总成与装配](./V4_SingleRail/rm65_v4_singlerail_assembly.png)

### 错位双轨版（[`V4_DualRail/`](./V4_DualRail/)）

![V4 双轨编号爆炸视图](./V4_DualRail/rm65_v4_exploded_numbered.png)

![V4 双轨总成与装配](./V4_DualRail/rm65_v4_dualrail_assembly.png)
