# tinyriscv 架构与 RTL 实现分析

> 本文档基于仓库当前 `tinyriscv/` 目录下的源码（[liangkangnan/tinyriscv](https://github.com/liangkangnan/tinyriscv)）逐模块分析而成，所有信号名、状态机、地址常量均已对照实际源码核实。目标读者：想要看懂这个 RV32IM CPU 具体是怎么用 RTL 实现的人。

## 目录

1. [项目概览](#1-项目概览)
2. [整体架构](#2-整体架构)
3. [CPU 流水线为什么是 3 级](#3-cpu-流水线为什么是-3-级)
4. [逐模块 RTL 实现解析](#4-逐模块-rtl-实现解析)
5. [外设模块解析](#5-外设模块解析)
6. [调试子系统](#6-调试子系统)
7. [验证与仿真流程](#7-验证与仿真流程)
8. [指令集支持范围](#8-指令集支持范围)
9. [建议的代码阅读路径](#9-建议的代码阅读路径)

---

## 1. 项目概览

tinyriscv 是作者从零开始手写的一颗 **RV32IM 单核 CPU**（配套有中文系列教程"从零开始写RISC-V处理器"），定位是教学/自学向的极简实现，而不是追求性能。它的核心特性：

- 支持 **RV32I 基础指令集 + M 扩展**（乘除法）+ **Zicsr 子集**，通过官方 `riscv-compliance` 一致性测试。
- **3 级流水线**：取指（IF）→ 译码（ID）→ 执行（EX），EX 阶段直接完成访存和寄存器写回。
- 支持**中断**（目前只接了一个定时器中断源）和**异常/陷阱**（ECALL/EBREAK/非法指令）。
- 支持通过 **JTAG**（遵循 RISC-V Debug Spec 的子集）用 OpenOCD 调试：暂停 CPU、读写寄存器、读写内存。
- 支持**UART 固件下载**：不用 JTAG 也能把编译好的程序烧进 ROM。
- 能跑 **FreeRTOS**（v10.3.1 移植）和 CoreMark 跑分（Artix-7 35T @ 50MHz 上约 2.4 分）。
- 自定义了一条简单总线 **RIB**（RISC-V Internal Bus）连接 CPU 核心与 6 个外设。

目录结构速览：

```
tinyriscv/
├── rtl/
│   ├── core/     CPU 流水线本体 + 总线仲裁 + 中断控制（本文重点）
│   ├── perips/   外设：rom、ram、uart、gpio、spi、timer
│   ├── soc/      顶层 SoC 集成（tinyriscv_soc_top.v）
│   ├── debug/    JTAG 调试模块、UART 固件下载模块
│   └── utils/    通用触发器/同步器等基础单元
├── tb/           testbench
├── sim/          仿真脚本（Icarus Verilog + gtkwave）
├── tests/        测试程序：isa 自测、riscv-compliance、example（C 例程/FreeRTOS）
├── tools/        工具链、OpenOCD 配置、UART 下载脚本
└── fpga/         Vivado 工程 / Artix-7 移植文档
```

---

## 2. 整体架构

顶层模块 `rtl/soc/tinyriscv_soc_top.v` 把 CPU 核心 `tinyriscv`、总线仲裁器 `rib`、6 个外设、JTAG 调试模块 `jtag_top`、UART 固件下载模块 `uart_debug` 全部例化并连接在一起：

```
                         ┌─────────────────────────┐
                         │       tinyriscv (CPU)     │
                         │  m0 = 数据访问  m1 = 取指  │
                         └──────┬───────────┬───────┘
                                │           │
        ┌───────────────┐      │           │      ┌──────────────┐
        │  jtag_top (m2) ├──────┤           ├──────┤ uart_debug   │
        │  JTAG 调试      │      │   RIB 总线 │      │ (m3, 固件下载)│
        └───────────────┘      │  (4主6从)   │      └──────────────┘
                                │  仲裁+地址译码
                                └─────┬───────┬───────┬──────┬──────┬────┐
                                      │       │       │      │      │    │
                                    s0:ROM  s1:RAM  s2:TIMER s3:UART s4:GPIO s5:SPI
```

RIB 总线（`rtl/core/rib.v`）是一个 **4 主设备 × 6 从设备的定长优先级 crossbar**，不是 AXI/Wishbone 这类标准协议，而是项目自定义的最简总线：

- **4 个主设备**：m0=CPU 执行阶段访存、m1=CPU 取指（恒定发请求）、m2=JTAG 调试模块、m3=UART 固件下载模块。
- **仲裁优先级**（固定优先级，`rib.v:118-133`）：`m3 > m0 > m2 > m1`，即固件下载 > CPU 数据访问 > JTAG 调试 > CPU 取指。只要 m0/m2/m3 中任意一个在请求，`hold_flag_o` 就置位，通知 CPU 暂停取指（取指优先级最低，被"插队"）。
- **地址译码**：取地址最高 4 位 `addr[31:28]` 选从设备，其余 28 位透传给从设备（`rib.v:161-337`），因此最多支持 16 个从设备、每个从设备独享 256MB 地址空间。
- **总线协议**：没有 ready/valid 握手，是纯组合逻辑路由——只要 ROM/RAM 这类从设备是"组合逻辑读"（见下），一个总线事务在同一个时钟周期内就能完成。

地址空间分配（6 个从设备，每个 256MB）：

| 从设备 | 基地址 | 内容 |
|---|---|---|
| s0 ROM | `0x0000_0000` | 存放程序指令（`rom.v`，深度 4096 字） |
| s1 RAM | `0x1000_0000` | 数据内存（`ram.v`，深度 4096 字） |
| s2 TIMER0 | `0x2000_0000` | 定时器（比较计数 + 中断） |
| s3 UART | `0x3000_0000` | 串口 |
| s4 GPIO | `0x4000_0000` | 通用 IO（2 个引脚） |
| s5 SPI | `0x5000_0000` | SPI 主机 |

顶层还把 `over`/`succ` 两个仿真探针直接连到寄存器堆里的 `x26`/`x27`（`tinyriscv_soc_top.v:142-150`），这是测试程序和 testbench 之间"跑完了/成功了"的通信约定，第 7 节会展开。

---

## 3. CPU 流水线为什么是 3 级

`rtl/core/tinyriscv.v` 按顺序例化：`pc_reg → if_id → id → id_ex → ex`，外加旁挂的 `regs`（寄存器堆）、`csr_reg`、`ctrl`（暂停/跳转仲裁）、`div`（除法器）、`clint`（中断/异常控制器）。

这**不是经典的 5 级流水线**，而是 **IF → ID → EX 三级流水线**：只有 `if_id` 和 `id_ex` 两级流水线寄存器，没有 `ex_mem`、`mem_wb`。原因是：

- ROM/RAM（`rtl/perips/rom.v`、`ram.v`）的读端口是**组合逻辑**（`always @(*)` 直接读数组），不是同步寄存器输出，所以访存请求发出去、同一周期内数据就回来了。
- `ex.v` 因此可以在**同一个周期内**：算出访存地址 → 收到 `mem_rdata_i` → 做字节/半字对齐 → 生成 `reg_wdata_o` → 直接驱动 `regs.v` 的写端口。等效于把经典流水线的 MEM 级和 WB 级都压缩进了 EX 级组合逻辑里。
- 正因为写寄存器和读寄存器之间只隔了一级触发器延迟，RAW 冒险不需要专门的转发单元，`regs.v` 里一行组合逻辑就够了（见 4.5 节）。

数据流（对照 `tinyriscv.v:150-367` 的例化连线）：

```
pc_reg.pc_o ──► rib_pc_addr_o（取指地址出总线）
             └► if_id.inst_addr_i

if_id (锁存指令+地址+中断位) ──► id (纯组合译码)
                                  │  reg1_raddr_o/reg2_raddr_o ──► regs 读端口(组合)
                                  │  op1/op2, op1_jump/op2_jump, csr_raddr
                                  ▼
                               id_ex (锁存译码结果)
                                  ▼
                                 ex (纯组合：ALU/乘法/访存地址生成/分支判定/中断覆盖)
                                  │
                     ┌────────────┼─────────────┬───────────────┐
                     ▼            ▼              ▼               ▼
              regs 写端口     csr_reg 写端口   rib_ex_*(总线)   div(多周期除法)/ctrl(跳转)
```

`ctrl.v` 汇总 4 路暂停/跳转请求，输出**分级的暂停信号** `Hold_Flag_Bus`（`defines.v:54-58`）：

```verilog
`define Hold_None 3'b000   // 不暂停
`define Hold_Pc   3'b001   // 只暂停 PC（等总线）
`define Hold_If   3'b010   // 暂停到 IF（未使用的中间级）
`define Hold_Id   3'b011   // 暂停整条流水线（跳转/除法/CLINT/JTAG halt）
```

优先级（`ctrl.v:48-66`）：跳转/EX 除法忙/CLINT 处理中 → `Hold_Id`（全流水线停）；否则总线仲裁没抢到 → `Hold_Pc`（只停 PC，等 RIB 把总线让出来）；否则 JTAG 要求 halt → `Hold_Id`。每一级流水线寄存器（`if_id`/`id_ex`）内部用共享的 `gen_pipe_dff`（`rtl/utils/gen_dff.v:18-43`）比较 `hold_flag_i` 是否达到自己的阈值，一旦达到，**不是保持旧值，而是强制输出默认值（气泡/NOP）**——这就是"暂停即插气泡"的实现方式，天然兼具了流水线冲刷（flush）的效果。

---

## 4. 逐模块 RTL 实现解析

### 4.1 `pc_reg.v` — PC 寄存器

优先级（从高到低，`pc_reg.v:35-48`）：复位/JTAG 复位请求 → 复位到 `0x0`；跳转标志有效 → 跳到 `jump_addr_i`；`hold_flag_i >= Hold_Pc` → 保持不变；否则 `pc + 4`。

### 4.2 `if_id.v` / `id_ex.v` — 流水线寄存器

两者都是对 `gen_pipe_dff` 的直接拼装（`if_id.v:38-50`）：

```verilog
wire hold_en = (hold_flag_i >= `Hold_If);
gen_pipe_dff #(32) inst_ff(clk, rst, hold_en, `INST_NOP, inst_i, inst);
```

`gen_pipe_dff`（`gen_dff.v:18-43`）的行为是：`!rst || hold_en` 时输出恒为 `def_val`（对指令通道是 `INST_NOP = 32'h1`，是一个专门造出来、译码结果全零的"假指令"，见 `defines.v:112-113`），否则正常打一拍传递输入。`id_ex.v` 结构一致，多打一拍传递译码后的操作数/CSR 相关信号。

### 4.3 `id.v` — 译码（纯组合逻辑）

按 `opcode`（`inst_i[6:0]`）做大 `case`，对每类指令产生：
- 通用寄存器读地址 `reg1_raddr_o`/`reg2_raddr_o`；
- ALU 操作数对 `op1_o`/`op2_o`（已经做好立即数选择和符号扩展，如 I-type 立即数 `op2_o = {{20{inst_i[31]}}, inst_i[31:20]}`，`id.v:94`）；
- 单独的跳转操作数对 `op1_jump_o`/`op2_jump_o`，专门给分支/JAL/JALR 算跳转目标用（例如 JAL 的 `op1_jump_o=inst_addr_i`, `op2_jump_o` 是 J-type 立即数拼接，`id.v:219-220`）；
- 寄存器/CSR 写使能和地址。

有个细节：DIV/DIVU/REM/REMU 在 `id.v` 里 `reg_we_o = WriteDisable`（`id.v:133`）——除法结果的写回不是从 `id`/`ex` 直接产生的，而是等 `div.v` 算完后再写，同时这里顺便把 `op1_jump_o/op2_jump_o` 设成 `(inst_addr_i, 4)`（`id.v:139-140`），供 `ex.v` 在除法期间把 PC 定住在"下一条指令"上。

### 4.4 `ex.v` — 执行（兼任 MEM + WB，纯组合逻辑）

这是整个核心里最大的模块，职责最多：

- **ALU**：共享加法器 `op1_add_op2_res = op1_i + op2_i`（`ex.v:131`）用于 ADD/ADDI/访存地址/AUIPC/LUI；有符号/无符号比较用 `$signed()` 做（`ex.v:138-141`）；移位分逻辑/算术两种（`SRI`/`SR` 通过 `inst_i[30]` 区分，用掩码拼出算术右移的符号扩展，`ex.v:335-339`）。
- **乘法**：`mul_temp = mul_op1 * mul_op2`（`ex.v:143`，32×32→64 位无符号乘法器）。为了用一个无符号乘法器实现 MULH（有符号×有符号取高位）和 MULHSU（有符号×无符号），先对负数操作数取补码翻转，乘完再按符号规则翻转回来（`ex.v:172-196`, `477-513`）。
- **访存地址与字节对齐**：`mem_raddr_index = addr & 2'b11` 取出地址低 2 位，决定从 32 位对齐的 `mem_rdata_i` 里取哪个字节/半字并做符号扩展（LB/LH/LBU/LHU，`ex.v:546-626`）；写操作则用**读-改-写**方式，把 `mem_rdata_i` 里不需要覆盖的字节和 `reg2_rdata_i` 里要写的字节拼成 `mem_wdata_o`（`ex.v:650-663` 等）——这只有在同周期能读到 `mem_rdata_i` 的前提下才能这样写。
- **分支/跳转判定**：每种分支指令算出 `jump_flag`/`jump_addr`（用 ID 阶段已经算好的 `op1_jump_add_op2_jump_res`，`ex.v:132`）；JAL/JALR/FENCE 无条件跳转，FENCE 被简化实现为"跳到 pc+4"（等效于一次流水线冲刷/空操作，`ex.v:807-816`）。
- **除法委托**：把 `div_start_o`、被除数/除数/操作码/写回地址甩给 `div.v`；`div_busy_i` 为真时置位 `div_hold_flag` 汇入 `hold_flag_o`，让整条流水线停下来等除法结果（`ex.v:198-245`）。
- **CSR 指令**：按 CSRRW/CSRRS/CSRRC/带立即数变体算出 `csr_wdata_o`，`rd` 总是拿到 CSR 的旧值（`ex.v:825-861`）。
- **中断覆盖逻辑**（关键机制，`ex.v:149-168`）：当 `clint` 模块拉高 `int_assert_i` 时，`ex.v` 用组合逻辑**强制**把这一周期原本要做的寄存器写、内存写、内存请求、CSR 写全部屏蔽掉，并把 `jump_flag_o`/`jump_addr_o` 强制改成跳到 `int_addr_i`——也就是说，正在执行的这条指令的副作用被"作废"，取而代之的是跳进异常/中断入口（或从入口跳回断点）。这是一段纯组合逻辑的多路选择，没有额外的流水线级参与。

### 4.5 `regs.v` — 通用寄存器堆

32×32 位寄存器数组，两个同步写端口（EX 写、JTAG 调试写，EX 优先，`regs.v:55-63`），两个异步组合读端口给 ID 用，另加一个 JTAG 专用读端口。`x0` 硬件接地：读地址是 0 直接返回 0，写地址是 0 直接丢弃写操作。

**RAW 冒险靠同周期旁路解决**（`regs.v:71-73`）：

```verilog
end else if (raddr1_i == waddr_i && we_i == `WriteEnable) begin
    rdata1_o = wdata_i;   // 直接把本周期正在写的数据转发给读端口
```

因为流水线只有 3 级、EX 直接写回，最多只存在"上一条指令刚写、这一条要读"这一种 1 周期冒险，用这行组合逻辑旁路就够了，不需要专门的转发单元（forwarding unit）扫描多级流水线寄存器。

### 4.6 `csr_reg.v` — CSR 寄存器堆

只实现了 8 个具名 CSR：`cycle`/`cycleh`（64 位自由运行周期计数器，复位撤销后一直加 1，`csr_reg.v:66-72`）、`mtvec`、`mcause`、`mepc`、`mie`、`mstatus`、`mscratch`（地址见 `defines.v:140-147`）。其余地址读为 0、写被忽略（`case` 的 `default` 分支）。

两个写入源仲裁（`csr_reg.v:86-135`）：EX 指令路径（`we_i`）优先于 CLINT 中断/异常处理路径（`clint_we_i`），因为不会同时发生（进 trap 时 EX 已经被中断覆盖逻辑屏蔽了写）。两个读端口（给 ID/EX 一个，给 CLINT 一个）都各自做了同地址同周期写穿透（write-through bypass，`csr_reg.v:142-144`, `180-182`）。`global_int_en_o = mstatus[3]` 是全局中断使能位，供 `clint.v` 判断要不要响应异步中断。

### 4.7 `div.v` — 除法器（33 周期移位减法/试商法）

四状态 FSM：`IDLE → START → CALC → END`。核心思路是经典的"逐位试商"：`count` 从 `32'h40000000` 开始每周期右移一位当计数器，`CALC` 状态每周期把被除数左移一位补进余数寄存器 `minuend`，判断 `minuend >= divisor_r` 决定商位是 0 还是 1，直到 32 位处理完（`div.v:160-181`）。

有符号除法（DIV/REM）先在 `START` 状态把负的被除数/除数转成补码形式的正数参与运算，同时记录 `invert_result` 标志（`div.v:127-150`），运算结束后在 `END` 状态按标志决定要不要把商/余数再取负（`div.v:183-207`）。除零特判（`div.v:109-118`）：`DIV`/`DIVU` 除以 0 结果是 `0xffffffff`，`REM`/`REMU` 除以 0 结果是被除数本身，符合 RISC-V 规范定义的行为。`busy_o` 从进入运算到结束一直为真，`ex.v` 靠它拉着流水线暂停。

### 4.8 `ctrl.v` — 暂停/跳转仲裁

见第 3 节，核心是优先级仲裁 4 路暂停请求，输出分级 `Hold_Flag_Bus`，同时把 EX 来的跳转信号透传给 `pc_reg`。

### 4.9 `clint.v` — 中断/异常控制器（trap 进入与返回）

两个联动的状态机：

**`int_state`（组合逻辑，检测触发条件，`clint.v:88-108`）**：
- 同步异常：`inst_i == ECALL || inst_i == EBREAK`，但要等 `div_started_i == DivStop`（当前没有除法在跑）才进 `S_INT_SYNC_ASSERT`——避免同步异常打断正在进行中的多周期除法。
- 异步中断：`int_flag_i != INT_NONE && global_int_en_i == True` → `S_INT_ASYNC_ASSERT`（当前只有一路 `INT_TIMER0`）。
- `inst_i == MRET`（固定编码 `32'h30200073`）→ `S_INT_MRET`，走返回流程。

**`csr_state`（时序逻辑，顺序写 CSR，`clint.v:110-215`）**：进入 trap 依次经过 `S_CSR_MEPC → S_CSR_MSTATUS → S_CSR_MCAUSE → S_CSR_IDLE`，每个状态各写一个 CSR：
1. `S_CSR_MEPC`：把断点地址写进 `mepc`。如果当前周期恰好有跳转发生就用 `jump_addr_i - 4` 反推原指令地址（因为异常发生时 EX 已经算出的跳转目标不是断点本身），否则直接用 `inst_addr_i`（异步中断时如果除法正在启动还要额外 `-4`，因为除法期间 PC 被 `div_jump_addr` 定在了下一条指令上，见 `clint.v:140-151`）。
2. `S_CSR_MSTATUS`：清掉 `mstatus` 的第 3 位（全局中断使能位），实现"进中断自动关中断"。
3. `S_CSR_MCAUSE`：写入异常/中断原因码（ECALL=11，EBREAK=3，非法指令兜底=10，定时器中断=`0x80000004`）。同一周期把 `int_assert_o` 拉高、`int_addr_o = mtvec`，通知 `ex.v` 跳进中断入口。

返回流程（MRET）只有一步 `S_CSR_MSTATUS_MRET`：把 `mstatus[7]`（陷入前保存的中断使能位）恢复回 `mstatus[3]`，同时 `int_assert_o` 拉高、`int_addr_o = mepc`，让 `ex.v` 跳回断点。

`hold_flag_o = (int_state != IDLE) | (csr_state != IDLE)`（`clint.v:85`），也就是说只要 trap 处理流程还没走完，整条流水线就一直被 `ctrl.v` 压着不能推进。

### 4.10 `rib.v` — 总线仲裁与地址译码

见第 2 节；实现上就是一个 `always @(*)` 大 `case`，按仲裁结果 `grant` 选中一个主设备，再按该主设备地址的高 4 位选中一个从设备，把地址/数据/写使能直接组合路由过去，读数据同一周期路由回来（`rib.v:136-338`）。

---

## 5. 外设模块解析

所有外设共享同一种简单从设备接口：`we_i`、`addr_i[31:0]`、`data_i`（写数据）、`data_o`（读数据），**没有 wait state / ready 信号**，默认单周期完成。

### 5.1 `rom.v` / `ram.v`

行为级存储器模型，`reg[31:0] _rom[0:4095]` / `_ram[0:4095]`（深度由 `defines.v` 的 `RomNum`/`MemNum` 定义），字寻址（`addr_i[31:2]`）。**读端口是组合逻辑**（这正是第 3 节里"EX 能单周期完成访存"的物理基础），写是同步的。ROM 也带写使能——不是真正意义上的只读存储器，是为了让固件下载 / JTAG 写内存路径能往里面灌程序。

### 5.2 `timer.v` — 定时器

寄存器：`0x0 CTRL`（bit0 使能、bit1 中断使能、bit2 中断挂起标志-写1清除）、`0x4 COUNT`（只读当前计数）、`0x8 VALUE`（比较值）。逻辑很直接：使能时每周期加 1，`count >= value` 时清零并置位挂起标志、同时**自动关闭使能**（一次性触发，`timer.v:88-91`），`int_sig_o = ctrl[2] & ctrl[1]`。这是 SoC 里目前唯一接入 `int_flag` 的中断源（`tinyriscv_soc_top.v:135`）。

### 5.3 `uart.v` — 串口（默认 115200 8N1）

寄存器映射：`0x00 CTRL`（tx/rx 使能）、`0x04 STATUS`（bit0 tx busy、bit1 rx over）、`0x08 BAUD`（分频系数，默认 `0x1B8` 对应 50MHz 时钟下 115200bps）、`0x0C TXDATA`、`0x10 RXDATA`。

- **TX**：经典 4 状态位移发送 FSM `IDLE→START→SEND_BYTE→STOP`（`uart.v:162-207`），按 `uart_baud` 分频计数逐位把 `tx_data` 移出去。
- **RX**：两级触发器同步 `rx_pin` 消除亚稳态，检测下降沿作为起始位（`uart.v:212-223`），之后用一个"每个波特率周期产生一次边沿脉冲"的计数器（`rx_clk_edge_cnt` 从 1 数到 9：1 个起始位 + 8 个数据位）逐位采样拼出 `rx_data`，采完置位 `rx_over`（`uart.v:271-327`）。

### 5.4 `gpio.v`

2 个引脚，每个引脚 2 位控制码（`00`=高阻、`01`=输出、`10`=输入），寄存器 `reg_ctrl`/`reg_data` 在 SoC 顶层驱动三态门（`tinyriscv_soc_top.v:221-225`：`gpio[i] = (ctrl==01)? data[i] : 1'bz`）。

### 5.5 `spi.v` — SPI 主机

寄存器：`CTRL`（使能、CPOL、CPHA、片选、时钟分频）、`DATA`（收发字节）、`STATUS`（忙标志）。实现方式和 UART 类似——按分频计数产生边沿，一字节传输拆成 18 个"边沿"，根据 CPHA 决定在哪些边沿移出 `mosi`/采样 `miso`。只支持单固定片选（无多路 CS）。

---

## 6. 调试子系统

`rtl/core` 只暴露了 JTAG 相关的**端口**（`jtag_reg_addr_i/data_i/we_i/data_o` 接到 `regs.v` 的调试端口，`jtag_halt_flag_i` 接到 `ctrl.v`，`jtag_reset_flag_i` 接到 `pc_reg.v`），真正的调试逻辑在 `rtl/debug/` 目录，作为 RIB 总线的 m2 主设备：

- **`jtag_driver.v`**：标准 16 状态 JTAG TAP 状态机（`TEST_LOGIC_RESET ... UPDATE_IR`），IR 寄存器选择 `BYPASS`/`IDCODE`/`DMI`/`DTMCS` 几种 DTM 寄存器，通过 TDI/TDO 移入移出 DMI 事务（地址 6 位+数据 32 位+操作 2 位）。用一对 `full_handshake_tx`/`full_handshake_rx`（4 相握手，`rtl/utils/full_handshake_tx.v`/`full_handshake_rx.v`）把请求从 JTAG 的 TCK 时钟域跨到系统时钟域。
- **`jtag_dm.v`**：实现 RISC-V Debug Spec 的一个子集——`dmstatus`/`dmcontrol`/`abstractcs`/`data0`/`command` 等寄存器，支持"abstract command"读写通用寄存器/CSR（通过 `dm_reg_we_o/addr_o/wdata_o` 打到 `regs.v` 的调试端口），以及 `sbcs`/`sbaddress0`/`sbdata0` 这组"System Bus Access"寄存器，让调试器可以直接经 RIB 总线读写内存（`dm_mem_*`，即 m2 主设备）。还能驱动 `dm_halt_req_o`/`dm_reset_req_o` 暂停/复位 CPU。
- **`jtag_top.v`**：把上面两个模块粘在一起，对外提供 `tinyriscv_soc_top.v` 例化用的整合接口。
- **`uart_debug.v`**（m3 主设备）：和标准调试协议无关，是项目自己发明的一套"串口烧录"机制——一个大状态机通过 UART 接收 131 字节一包的数据（带 CRC16 校验），逐字写入 ROM（起始地址 0），回 ACK(`0x06`)/NAK(`0x15`)。由顶层 `uart_debug_pin` 输入引脚使能。

配套工具：`tools/openocd/tinyriscv.cfg`（OpenOCD JTAG 配置）、`tools/tinyriscv_fw_downloader.py`（UART 下载脚本）。

---

## 7. 验证与仿真流程

- **仿真器**：Icarus Verilog（iverilog + vvp）+ gtkwave 看波形，不是 Verilator。
- **testbench**：`tb/tinyriscv_soc_tb.v` 例化 `tinyriscv_soc_top`，产生 50MHz 时钟，用 `$readmemh("inst.data", ...u_rom._rom)` 把程序直接灌进 ROM 的行为级数组。
- **通过/失败约定**：测试程序执行完毕后把 `x26` 置 1（"跑完了"），把 `x27` 置 1/0 表示成功/失败——这是经典 riscv-tests 风格的自检约定，testbench 轮询这两个寄存器判断结果，失败时把 32 个通用寄存器都打印出来方便调试。
- **`sim/` 下的 Python 脚本**：`compile_rtl.py` 拼出完整的 `iverilog` 编译命令（显式列出 core/perips/debug/soc/utils 下所有源文件）；`sim_new_nowave.py`/`sim_default_nowave.py` 跑仿真、检查控制台 "PASS"；`test_all_isa.py` 批量跑 ISA 测试。
- **`tests/` 三类测试来源**：
  - `tests/isa`：自建的 RV32UI/RV32UM 指令级测试（riscv-tests 风格）。
  - `tests/riscv-compliance`：官方 riscv-compliance 套件（rv32i/rv32im/rv32Zicsr/rv32Zifencei）。
  - `tests/example`：C 语言例程（simple/gpio/spi_master/timer_int/uart_tx/uart_rx/coremark）+ FreeRTOS 移植，用 `riscv-none-embed-gcc` 工具链编译。

---

## 8. 指令集支持范围

| 类别 | 支持情况 |
|---|---|
| RV32I 基础指令 | 全部支持：算术/逻辑/移位（含立即数版本）、访存 LB/LH/LW/LBU/LHU/SB/SH/SW、分支 BEQ/BNE/BLT/BGE/BLTU/BGEU、JAL/JALR、LUI/AUIPC、FENCE（简化为跳过）、ECALL/EBREAK |
| M 扩展 | MUL/MULH/MULHSU/MULHU、DIV/DIVU/REM/REMU（`div.v` 多周期实现） |
| Zicsr | CSRRW/CSRRS/CSRRC/CSRRWI/CSRRSI/CSRRCI，但后端只实现了 8 个具名 CSR（`cycle`/`cycleh`/`mtvec`/`mcause`/`mepc`/`mie`/`mstatus`/`mscratch`），其余地址读 0 写空 |
| 特权/中断 | MRET（固定指令编码识别）、机器模式的异常入口（ECALL/EBREAK/非法指令）+ 一路定时器中断 |
| **未实现** | 压缩指令（C 扩展）、原子指令（A 扩展）、浮点（F/D）、完整的机器模式 CSR 空间（无 `satp`/`medeleg`/PMP 等）、S 模式/用户模式特权分级 |

---

## 9. 建议的代码阅读路径

如果想按"由简到繁"的顺序把这个核读透，建议这样走：

1. **先看常量表**：`rtl/core/defines.v`——把所有 opcode/funct3/funct7 编码、CSR 地址、Hold 常量过一遍，后面看每个模块的 `case` 语句才不会一头雾水。
2. **数据通路主线**：`pc_reg.v` → `id.v` → `ex.v` → `regs.v`，这四个文件构成了"取指-译码-执行-写回"最核心的组合逻辑数据通路，先不管暂停/中断，理解一条指令是怎么被拆解、计算、写回的。
3. **流水线寄存器与暂停机制**：`if_id.v`/`id_ex.v` + `rtl/utils/gen_dff.v` 的 `gen_pipe_dff`，再看 `ctrl.v` 怎么把各路暂停请求汇总成分级 hold 信号。
4. **顶层接线**：`tinyriscv.v`，把上面几个模块怎么连起来的对着第 3 节的数据流图过一遍。
5. **多周期/异常机制**：`div.v`（多周期除法怎么让流水线停下来再继续）、`clint.v`（trap 进入/退出的双状态机）、`ex.v` 里的"中断覆盖逻辑"段落。
6. **总线与外设**：`rib.v` 仲裁 + 地址译码，再挑一两个外设（建议先看 `timer.v`，最简单；再看 `uart.v`，理解典型的分频+移位串口实现套路）。
7. **调试模块**（可选，相对独立）：`jtag_driver.v`（TAP 状态机）→ `jtag_dm.v`（DM 寄存器和 abstract command）。
8. 全程可以配合仓库根目录 `README.md` 以及 `pic/arch.jpg`、`pic/addr_alloc.jpg` 两张图看，作者的中文系列教程也是逐模块讲解的，可以和本文档对照阅读。
