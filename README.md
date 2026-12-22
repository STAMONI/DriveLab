# DriveLab · 双足机械鸭（`duck` 分支）

本分支是 DriveLab 的**双足机械鸭终端**：一只由 15 个飞特 HD1910 舵机驱动的 Microduck 机器人鸭（Radxa ZERO 3W + control.102 固件），配电脑端「中控」完成连接、标定、动作、语音 AI 与对外演示。

与 DriveLab 其它分支的关系见 [main 分支 README](https://github.com/STAMONI/DriveLab/blob/main/README.md)：`roscar` = ROS 车，`RC_Car` = RC 车，`duck` = 双足机械鸭。

---

## 一、目录结构

| 目录 | 内容 |
| --- | --- |
| `Microduck-Console-Studio-V260/` | **电脑端中控**（Python 3.9+，无第三方依赖；`static/` 是网页前端）。包含随包固件 `updates/Microduck-Robotd-FT6-R17.tar.gz`、动作模型、3D 模型、许可证。**日常使用只需要这一个目录。** |
| `microduck-kissqy-main/` | 上游复刻工程（kissqy）：固件 Rust 源码、硬件工程、3D 打印件、模型来源记录、刷机/组装/训练文档。刷机或改固件时查阅。 |

> 工作区里原有的 `yanshiduck` / `nailongduck` 两份目录经逐文件对比：`microduck-kissqy-main` 完全一致，中控只有展示页/动作面板这一组改动不同（`yanshiduck` 是新版）。分支里只保留一份，两只鸭子都用同一份中控，以不同端口/SSH 地址分别连接。

---

## 二、快速开始（Windows）

**准备**：一台 Windows / macOS / Linux 电脑（Python 3.9+）和已刷入 R2 镜像（control.102）的鸭子，两者在同一局域网。

```bat
:: ① 已经知道鸭子 IP：自动连接 Zero，并打开对外展示页
start-demo.cmd radxa@192.168.1.50

:: ② 还不知道 IP / 先开页面：只打开展示页，再从页面右上角「技术中控」连接
start-demo.cmd

:: ③ 技术中控（连接、标定、固件、日志、动作面板、AI 智能体）
start.cmd
```

macOS / Linux 用 `bash start.command`（参数同上，`--demo` 打开展示页）。

**演示前的三步**（中控或展示页都可以点）：

1. 连上 Zero（技术中控顶部的 SSH 表单，或 `start-demo.cmd radxa@<IP>`）
2. 点 **Start · 回 HOME**，等鸭子站稳
3. 再点 **Start · 进入保持**，状态徽标变成「就绪」

之后就可以点演示流程 / 单个动作，或者按住遥控方向键带它走。

---

## 三、展示页（对外演示用）

打开 `http://127.0.0.1:<端口>/showcase.html`（`start-demo.cmd` 会直接打开）。

| 区域 | 内容 |
| --- | --- |
| 实时姿态 | 3D 鸭子实时姿态，可拖动旋转、切换正面/侧面/俯视 |
| 演示流程 | 5 个一键流程，带进度与停止 |
| 单个动作 | 固件里已装的动作 + 13 个官方表情（来自 `robot.skills`） |
| 遥控 | 前进/后退/左移/右移/左转/右转（按住走、松手停）、回 HOME、进入/结束保持 |
| 车辆 | 两张车辆信息卡（速度、电量、里程、朝向、曲线），数据在 `static/vehicles.json` |

**5 个演示流程**（详见 `Microduck-Console-Studio-V260/docs/SHOWCASE.md`）：

| # | 流程 | 步骤 |
| --- | --- | --- |
| 1 | 打个招呼 | 点头 → 好奇 → 兴奋 |
| 2 | 才艺表演 | 兴奋 → 前滚翻 → 大笑 → 装死 |
| 3 | 捡球小助手 | 好奇 → 低头捡物 → 点头 |
| 4 | 坐下休息 | 坐下 → 难过 → 思考 → 站起 |
| 5 | 踢球挑战 | 生气 → 左脚踢 → 右脚踢 → 不服气 |

没装的模型会自动跳过。车辆卡片目前是 `source: "example"` 的示例数据（右上角标「示例数据」），把真实数值写进 `static/vehicles.json` 并把 `source` 改为 `live` 即可。

---

## 四、语音 AI（豆包实时语音 + 方舟视觉）

在技术中控的「**AI 智能体 · 语音与视觉**」区填写并保存：

| 字段 | 填什么 | 去哪里拿 |
| --- | --- | --- |
| 豆包密钥 | **豆包语音 API Key**（`X-Api-Key`） | 火山引擎 → 豆包语音控制台 → API Key 管理（并开通「端到端实时语音 Seeduplex」） |
| 视觉 KEY | **火山方舟 API Key**（`Bearer`，`ark-…`） | 火山方舟控制台 → API Key 管理 |
| 视觉模型 | 已开通的方舟视觉模型 ID，例如 `doubao-seed-2-0-lite-260428` | 方舟「开通管理」里开通即可用；默认的 mini 若未开通会报「模型未开通」 |

注意：火山引擎的 **Access Key / Secret Key（AK/SK）不是模型 API Key**，两者不能互填；豆包语音 Key 与方舟 Key 也是两把不同的 Key。

- 配置保存到**本机用户目录**（不随仓库分发、不含在本分支中）：
  - Windows：`%LOCALAPPDATA%\MicroduckConsole\ai-voice.json`（DPAPI 加密）
  - macOS：`~/Library/Application Support/MicroduckConsole/ai-voice.json`
  - Linux：`~/.config/MicroduckConsole/ai-voice.json`
- 换一台电脑要重新填一次 Key；填完点「启动 AI」。麦克风和喇叭在鸭子的 HAT 上，所以要站在鸭子旁边说话。
- 语音要让鸭子做动作时，同样需要先「回 HOME」再「进入保持」。

---

## 五、本分支相对上游新增/修改了什么

| 内容 | 位置 | 说明 |
| --- | --- | --- |
| 动作面板 | `static/actions.js`、`static/action-panel.css`、`index.html`、`app.js` | 一键执行固件已装动作 + 13 表情；与手柄发同一条 `robot.do`；见 `docs/ACTION-PANEL.md` |
| 展示页 | `static/showcase.html`、`showcase.css`、`showcase.js`、`static/demo-modes.js`、`static/vehicles.json`、`start-demo.cmd`、`console.py --demo` | 5 个演示流程、遥控、3D 姿态、车辆卡片；见 `docs/SHOWCASE.md` |
| 控制接口 | `/api/control` 新增 `action` / `catalog`；`remote_input.py` 白名单：`robot.do/head/mouth/move/init/enable` | 与手柄同一通道与范围校验（`vx≤0.3`、`vy≤0.2`、`vyaw≤1.5`），不新增固件 API |
| 测试 | `verification/test_action_panel_v261.py`、`verification/test_demo_modes_v261.mjs` | 后端 13 项 + 流程 4 组断言 |

上游原始说明见 `Microduck-Console-Studio-V260/README.zh-CN.md`，固件/硬件/复刻流程见 `microduck-kissqy-main/README.md`。

---

## 六、固件与硬件

- 鸭子出厂镜像：R2（Microduck 0.15.1 / control.102），新装或重刷见 `microduck-kissqy-main/docs/MICRODUCK-BUILD-GUIDE.md`。
- 中控升级固件：技术中控 → 系统维护 → 随包固件（`Microduck-Console-Studio-V260/updates/Microduck-Robotd-FT6-R17.tar.gz`），无需重刷 TF 卡。
- 刷机配网、标定、手柄修复、动作模型来源等见 `microduck-kissqy-main/docs/` 与 `Microduck-Console-Studio-V260/docs/`。

## 七、排障速查

| 现象 | 处理 |
| --- | --- |
| 页面按钮全是灰的 / 徽标写「先回 HOME」「进入保持」 | 按提示点 Start 或页面按钮，等 IMU/力矩就绪 |
| 点动作被拒绝 | 看面板下方原因；未 HOME、策略未启用、模型没装都会拒绝，**不会自动重试** |
| 真手柄接入后网页遥控没反应 | 实体手柄优先，网页输入暂停；断开实体手柄即恢复 |
| 语音 AI 连不上 | 检查豆包语音 Key 是否有效、Seeduplex 是否开通、Zero 是否联网 |
| 识图报「模型未开通」 | 到方舟控制台「开通管理」开通该模型，或把「视觉模型」改成已开通的模型 ID |
| 展示页车辆是示例数字 | 正常，替换 `static/vehicles.json` 并把 `source` 改为 `live` |

## 八、许可

- `microduck-kissqy-main`：上游 kissqy 复刻工程，原创中控/模型等按**个人非商业**许可，第三方内容沿用各自许可，详见其 `LICENSE`、`microduck-hd1910/LICENSES/` 与文档。
- `Microduck-Console-Studio-V260`：随附许可见其 `licenses/` 目录与 `THIRD_PARTY_NOTICES.md`。
