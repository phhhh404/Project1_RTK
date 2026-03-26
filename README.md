# RTK Processor - 实时动态定位处理系统

一个用于GPS/BDS卫星导航系统的RTK（实时动态定位）数据处理软件。支持双频观测值处理、模糊度固定和基线解算。

## 功能特性

- **多系统支持**: 同时处理GPS（L1/L2）和BDS（B1/B3）卫星信号
- **双频处理**: 利用双频观测值进行电离层延迟校正
- **RTK定位**: 实现厘米级精度的实时动态定位
- **模糊度固定**: 使用LAMBDA算法进行整周模糊度固定
- **多模式运行**: 支持文件模式和实时网络模式
- **数据输出**: 生成ENU误差、卫星数量和固定状态统计文件

## 系统架构

### 主要模块

1. **数据解码模块** (`Decode.cpp`): 解析NovAtel OEM7二进制数据格式
2. **卫星位置计算** (`SatPos.cpp`): 计算卫星位置、速度和钟差
3. **单差/双差处理** (`single_diff.cpp`): 生成站间单差和星间双差观测值
4. **矩阵运算库** (`M_new.h`, `Matrix.cpp`): 提供矩阵运算和LAMBDA算法实现
5. **时间同步** (`RTKTime.cpp`): 处理基站和流动站的时间同步
6. **坐标转换** (`CoordinateConvert.cpp`): ECEF、ENU和地理坐标转换

### 数据结构

- `rawdata`: 基站和流动站的原始观测数据容器
- `M`: 动态矩阵类，支持基本矩阵运算和Cholesky分解
- `GPSTIME`: GPS时间表示（周+周内秒）
- `SATOBSDATA`: 卫星观测数据结构

## 构建说明

### 依赖项

- **编译器**: C++11兼容编译器（g++ ≥ 4.8, clang ≥ 3.3, MSVC ≥ 2015）
- **CMake**: ≥ 3.10（用于构建）
- **系统库**:
  - Linux: pthread, m (数学库)
  - Windows: ws2_32 (Winsock2)

### 构建步骤

```bash
# 克隆仓库
git clone <repository-url>
cd RTKProcessor

# 创建构建目录
mkdir build
cd build

# 配置和构建
cmake ..
make

# 或者使用并行编译
make -j4
```

### Windows构建

```bash
# 使用Visual Studio
cmake -G "Visual Studio 16 2019" ..
# 然后打开生成的解决方案文件
```

## 使用方法

### 基本运行

```bash
# 进入构建目录
cd build

# 运行程序
./rtk_processor
```

### 运行模式

程序启动后会提示选择运行模式：

1. **实时模式** (模式0): 通过网络Socket连接接收实时数据
   - 基站IP: 8.148.22.229:7002
   - 流动站IP: 8.148.22.229:5002

2. **文件模式** (模式1): 处理本地二进制文件
   - 基站文件: `./data/oem719-202510311730-base.bin`
   - 流动站文件: `./data/oem719-202510311730-rover.bin`

### 数据准备

1. 创建数据目录:
   ```bash
   mkdir -p data
   ```

2. 将NovAtel OEM7二进制数据文件放入`data/`目录

3. 程序会自动创建`output/`目录并生成以下文件:
   - `ENU_Errors.txt`: 东-北-天方向误差
   - `Satellite_Counts.txt`: GPS/BDS卫星数量统计
   - `Fix_Status.txt`: 模糊度固定状态

## 算法说明

### RTK定位流程

1. **数据解码**: 解析二进制观测数据
2. **时间同步**: 对齐基站和流动站观测时刻
3. **卫星位置计算**: 使用广播星历计算卫星位置
4. **单差处理**: 生成站间单差观测值
5. **双差处理**: 生成星间双差观测值
6. **浮点解算**: 使用最小二乘法计算浮点解
7. **模糊度固定**: 使用LAMBDA算法固定整周模糊度
8. **固定解算**: 使用固定模糊度计算厘米级定位结果

### LAMBDA算法

- 使用Cholesky分解进行模糊度方差-协方差矩阵降相关
- 支持ratio检验，默认阈值3.0
- 返回最优和第二优的模糊度候选解

## 文件结构

```
RTKProcessor/
├── CMakeLists.txt          # CMake构建配置
├── README.md              # 本文档
├── main.cpp               # 主程序入口
├── const.h                # 常数定义（光速、地球半径等）
├── struct.h               # 数据结构定义
├── M_new.h                # 矩阵类实现
├── Matrix.h               # 矩阵运算函数声明
├── Matrix.cpp             # 矩阵运算函数实现
├── Decode.h/.cpp          # 数据解码模块
├── RTKTime.h/.cpp         # 时间同步模块
├── SatPos.h/.cpp          # 卫星位置计算
├── single_diff.h/.cpp     # 单差/双差处理
├── SPP.h/.cpp             # 单点定位
├── CoordinateConvert.h/.cpp # 坐标转换
├── TimeConvert.h/.cpp     # 时间转换
├── Error.h/.cpp           # 错误处理
├── fuhong.h/.cpp          # 模糊度处理
├── sockets.h/.cpp         # 网络Socket封装
├── Hop.h/.cpp             # 跳频处理
├── CreateM.h/.cpp         # 矩阵创建
└── LSQ.h                  # 最小二乘相关
```

## 输出格式

### ENU_Errors.txt
```
Week SOW E(m) N(m) U(m)
2265 345600.000000 0.123456 -0.234567 0.345678
```

### Satellite_Counts.txt
```
Week SOW GPS_Num BDS_Num
2265 345600.000000 8 6
```

### Fix_Status.txt
```
Week SOW Is_Fixed(1=Yes,0=No)
2265 345600.000000 1
```

## 开发指南

### 代码规范

- 使用C++11标准
- 头文件使用`#pragma once`防止重复包含
- 矩阵运算使用自定义`M`类
- 错误处理使用异常和返回码结合

### 扩展功能

要添加新功能：

1. **支持新GNSS系统**:
   - 在`const.h`中添加新系统的常数
   - 在`struct.h`中扩展`GNSSsys`枚举
   - 修改`Decode.cpp`支持新数据格式

2. **改进算法**:
   - 修改`single_diff.cpp`中的双差处理逻辑
   - 调整`fuhong.cpp`中的模糊度固定策略

3. **添加输出格式**:
   - 扩展`main.cpp`中的文件输出部分
   - 支持NMEA、RTCM等标准格式

## 故障排除

### 常见问题

1. **编译错误 "winsock2.h: No such file or directory"**
   - 在Linux上编译时，确保已修复跨平台兼容性
   - 已通过条件编译解决

2. **运行时找不到数据文件**
   - 确保`data/`目录存在且包含正确的二进制文件
   - 检查文件路径权限

3. **Socket连接失败**
   - 检查网络连接和防火墙设置
   - 验证IP地址和端口号

4. **内存泄漏**
   - 程序使用`new/delete`管理内存，确保正确配对
   - 考虑使用智能指针进行重构

### 调试建议

- 启用详细日志输出（修改`main.cpp`中的输出语句）
- 使用Valgrind检查内存问题
- 分析生成的输出文件验证算法正确性

## 许可证

本项目采用MIT许可证。详见[LICENSE](LICENSE)文件。

## 贡献指南

欢迎提交Issue和Pull Request。贡献前请：

1. 阅读代码规范和开发指南
2. 确保代码通过编译和基本测试
3. 更新相关文档

## 致谢

- 感谢所有GNSS开源项目的启发
- 特别感谢NovAtel提供的数据格式文档

## 参考文献

1. Teunissen, P. J. G. (1995). The least-squares ambiguity decorrelation adjustment: a method for fast GPS integer ambiguity estimation.
2. Hofmann-Wellenhof, B., Lichtenegger, H., & Wasle, E. (2007). GNSS - Global Navigation Satellite Systems.
3. NovAtel. (2020). OEM7 Family Firmware Reference Manual.
## GitHub仓库设置

要将此项目上传到GitHub，请按以下步骤操作：

### 1. 在GitHub上创建新仓库
1. 登录GitHub账号
2. 点击右上角"+"图标，选择"New repository"
3. 输入仓库名称（如"RTK-Processor"）
4. 选择公开（Public）可见性
5. **不要**初始化README、.gitignore或许可证文件（本地已有）
6. 点击"Create repository"

### 2. 推送本地代码到GitHub
```bash
# 添加远程仓库（将<username>替换为你的GitHub用户名）
git remote add origin https://github.com/<username>/<repository-name>.git

# 推送代码
git push -u origin main
```

### 3. 后续维护
```bash
# 拉取最新更改
git pull origin main

# 提交新更改
git add .
git commit -m "描述更改内容"
git push origin main
```

### 4. 使用GitHub Pages（可选）
要创建项目文档网站：
1. 进入仓库设置 → Pages
2. 选择"main"分支作为源
3. 选择"/ (root)"文件夹
4. 点击保存，网站将发布在 `https://<username>.github.io/<repository-name>`

### 故障排除
- **认证失败**: 使用SSH密钥或GitHub令牌替代HTTPS
- **推送被拒绝**: 确保远程仓库为空，或使用 `git push -f origin main`（强制推送，谨慎使用）
- **分支名称不匹配**: 如果远程使用"master"而非"main"，使用 `git push -u origin main:master`

如需帮助，请参考[GitHub文档](https://docs.github.com/)。
