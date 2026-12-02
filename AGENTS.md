## 1. 硬件和项目事实

- MCU: STM32G474，Cortex-M4F @170MHz
- 该项目是mcu实时控制机械臂各个关节电机，做好底层控制任务和上位机通信，包括数据处理脚本。mcu代码放在USER_CODE，数据处理脚本放在scripts，机械臂模型文件相关处理放在~/mujoco_project/experiment_one,讨论方案文档在plan，data是收集的数据
- wsl系统下linux，内存只有8GB.

## 2. 实时纪律

- ISR 内部**不得调用任何 FreeRTOS API**。
- 需要从 ISR 通知任务时，只使用 `FromISR` 版本，并显式检查 `pxHigherPriorityTaskWoken`，在退出前调用 `portYIELD_FROM_ISR`。
- 位置/速度环任务**不得忙等**，必须由定时器中断通过任务通知或信号量触发。
- 任何新增任务必须写明：优先级、周期（或触发源）、最坏执行时间预算（WCET）。未标注者视为未完成。

## 3. 分层边界

- mcu用户层代码放入USER_CODE，并已经做好分层。处理数据脚本放入scripts。机械臂模型文件相关处理放在~/mujoco_project/experiment_one。
- 应用逻辑（机械臂运动学、轨迹规划、状态机）**不得直接包含 FreeRTOS 头文件**；只能通过 `osal/` 或项目已有的 OS 抽象头文件访问 RTOS 原语。
- 新增外设访问前，先确认在USER_CODE/device或者USER_CODE/hal或者USER_CODE/int是否已有对应 driver；没有则先在 `USER_CODE/hal` 中创建封装，不得在任务函数里就地操作外设。

## 4. Pixi / Python 数据处理纪律

- **所有 Python 命令必须带 `pixi run` 前缀**。禁止直接运行 `python`、`pytest`、`ruff` 等系统级命令，系统 Python 未为本仓库配置。
- 数据处理脚本的入口统一为 `pixi run <task>`，task 在 `pixi.toml` / `pyproject.toml` 中定义；新增脚本必须同时注册 task。
- Python 依赖只通过 `pixi.toml` 或 `[tool.pixi]` 修改，**不手工 `pip install`**。修改后运行 `pixi install` 同步 `.pixi/`。
- figaroh在~/mujoco_project/figaroh-plus

## 5. 验证与完成定义

改动被视为“完成”前，至少满足：

- [ ] 固件：cmake构建通过，无新增 warning。
- [ ] 固件：若改动涉及 ISR 或任务优先级，中断任务并提出。
- [ ] Python：`pixi run test` 通过；涉及数据解析的改动，附带至少一个真实日志片段或合成样本的解析结果。
- [ ] 若未实际在硬件/目标板上验证，必须明确写“未硬件验证”，不得声称“实时性能已确认”。
- [ ] 添加合适的中文注释。

## 6. 禁止事项

- 禁止在 ISR 中使用 `malloc/free`、阻塞式 RTOS API、浮点 printf。
- 禁止在应用层直接包含 `FreeRTOS.h` / `task.h` / `semphr.h`。
- 禁止绕过 `pixi run` 直接调用系统 Python。
- 禁止在未测量 WCET 的情况下宣称某个任务“满足 1kHz 实时要求”。
