# YH-JM2（80 系列）机械模型

[返回项目说明](../../README.md#当前电机) · 硬件资料：[EasyEDA 源工程](../../hardware/JM2/ProPrj_YH-JM2.epro2) · [原理图](../../hardware/JM2/SCH_YH-JM2.pdf) · [Gerber](../../hardware/JM2/Gerber_YH-JM2.zip) · [BOM](../../hardware/JM2/BOM_YH-JM2.xlsx)

查看整机时，直接打开[整机装配体](asm/YH-JM2装配体开源版本.STEP)。整机和 WK5515H 子装配体均内含零件几何，可单独打开。

下表列出 2 个装配体和 24 个零件模型（12 个结构件、8 个齿轮、4 个 WK5515H 无框电机零件）；轴承、输出销、磁铁等标准件已包含在整机装配体中，不再单独拆出。STEP 内部名称保持不变，可用原文件名在装配树中查找零件。

## [装配体](asm/)

| STEP 模型 | 原文件名 |
| --- | --- |
| [YH-JM2装配体开源版本.STEP](asm/YH-JM2装配体开源版本.STEP) | `80系列.step` |
| [YH-JM2无框电机子装配体（WK5515H）开源版本.STEP](asm/YH-JM2无框电机子装配体（WK5515H）开源版本.STEP) | `WK5515H模型.step` |

## [结构件](cnc/)

| STEP 模型 | 原文件名 |
| --- | --- |
| [YH-JM2后壳开源版本.STEP](cnc/YH-JM2后壳开源版本.STEP) | `后壳z80.step` |
| [YH-JM2定子架开源版本.STEP](cnc/YH-JM2定子架开源版本.STEP) | `定子架.step` |
| [YH-JM2电机下支架开源版本.STEP](cnc/YH-JM2电机下支架开源版本.STEP) | `电机下支架.step` |
| [YH-JM2电机输出盘开源版本.STEP](cnc/YH-JM2电机输出盘开源版本.STEP) | `电机输出盘-80.step` |
| [YH-JM2一级行星输出架开源版本.STEP](cnc/YH-JM2一级行星输出架开源版本.STEP) | `一级行星输出架.step` |
| [YH-JM2一级行星输出架转二级太阳齿架开源版本.STEP](cnc/YH-JM2一级行星输出架转二级太阳齿架开源版本.STEP) | `一级行星输出架转二级太阳齿架.step` |
| [YH-JM2二级行星壳体垫片开源版本.STEP](cnc/YH-JM2二级行星壳体垫片开源版本.STEP) | `二级行星壳体垫片.step` |
| [YH-JM2输出法兰开源版本.STEP](cnc/YH-JM2输出法兰开源版本.STEP) | `输出法兰.step` |
| [YH-JM2输出法兰上盘开源版本.STEP](cnc/YH-JM2输出法兰上盘开源版本.STEP) | `输出法兰up.step` |
| [YH-JM2输出法兰轴承上端盖开源版本.STEP](cnc/YH-JM2输出法兰轴承上端盖开源版本.STEP) | `输出法兰轴承上端盖.step` |
| [YH-JM2输出法兰轴承下支座开源版本.STEP](cnc/YH-JM2输出法兰轴承下支座开源版本.STEP) | `输出法兰轴承下支座.step` |
| [YH-JM2磁编主轴开源版本.STEP](cnc/YH-JM2磁编主轴开源版本.STEP) | `磁编主轴.step` |

## [减速齿轮与磁编齿轮](gears/)

齿轮文件名中的数字表示齿数 × 模数。

| STEP 模型 | 原文件名 |
| --- | --- |
| [YH-JM2一级太阳轮14×0.5开源版本.STEP](gears/YH-JM2一级太阳轮14×0.5开源版本.STEP) | `一级太阳齿14×0.5.step` |
| [YH-JM2一级行星轮16×0.5开源版本.STEP](gears/YH-JM2一级行星轮16×0.5开源版本.STEP) | `一级行星齿16×0.5.step` |
| [YH-JM2一级内齿圈46×0.5开源版本.STEP](gears/YH-JM2一级内齿圈46×0.5开源版本.STEP) | `一级内齿圈46×0.5.step` |
| [YH-JM2二级太阳轮15×0.6开源版本.STEP](gears/YH-JM2二级太阳轮15×0.6开源版本.STEP) | `二级太阳齿15x06.step` |
| [YH-JM2二级行星轮45×0.6开源版本.STEP](gears/YH-JM2二级行星轮45×0.6开源版本.STEP) | `二级行星齿45×0.6.step` |
| [YH-JM2二级内齿圈105×0.6开源版本.STEP](gears/YH-JM2二级内齿圈105×0.6开源版本.STEP) | `二级内齿圈105×0.6.step` |
| [YH-JM2中心磁编齿轮30×0.5开源版本.STEP](gears/YH-JM2中心磁编齿轮30×0.5开源版本.STEP) | `磁编齿轮30×0.5.step` |
| [YH-JM2侧边磁编齿轮31×0.5开源版本.STEP](gears/YH-JM2侧边磁编齿轮31×0.5开源版本.STEP) | `磁编齿轮31×0.5.step` |

## [WK5515H 无框电机零件](motor/)

部分原文件名仅含型号和下划线。下列零件名根据模型形状和在子装配体中的位置判定。

| STEP 模型 | 原文件名 |
| --- | --- |
| [YH-JM2无框电机定子开源版本.STEP](motor/YH-JM2无框电机定子开源版本.STEP) | `5515________.step` |
| [YH-JM2无框电机转子外壳开源版本.STEP](motor/YH-JM2无框电机转子外壳开源版本.STEP) | `WK5515-0.step` |
| [YH-JM2无框电机转子磁钢开源版本.STEP](motor/YH-JM2无框电机转子磁钢开源版本.STEP) | `5515____.step` |
| [YH-JM2无框电机磁钢定位环开源版本.STEP](motor/YH-JM2无框电机磁钢定位环开源版本.STEP) | `WK55________.step` |
