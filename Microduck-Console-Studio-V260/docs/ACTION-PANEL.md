# 动作面板：把已装动作接到网页按钮

本页记录中控侧的“动作面板”扩展：一键执行机器人**已经装好**的动作与官方表情。这一页不新增动作、不训练模型、不改固件，也不扩大 `robotd` 的 API。

对外演示请用精简的展示页（5 个演示流程 + 遥控 + 车辆卡片），见 [SHOWCASE.md](SHOWCASE.md)。

## 为什么不是给手柄加按键

固件里可绑定的按键只有五个，而且**已经占满**：`a=ground_pick`、`x=roulade`、`lb=kick_left`、`rb=kick_right`、`dpad_down=sit_toggle`（定义见 [robotd-selftrained.toml](../../microduck-kissqy-main/versions/v260/firmware/config/robotd-selftrained.toml#L63-L70)，协议见 `PadParams::BUTTONS`）。`B`、`R3`、方向键 ↑ / ← / → 在 `padd` 里各有固定用途（身体姿态模式、未绑定、模式切换、装死、飞特后端不支持），**不在绑定表内**。

要让它们可绑，得同时改 `padd`、`robotd` 与 `robotd-params` 并 bump `API_VERSION`，还会把“停下来的那个键”挪进配置——这是改固件的范围，不是中控能做的。所以本扩展把动作放到网页按钮上：点按钮与按手柄 A/X/LB/RB/↓ 发的是**同一条 `robot.do`**。

## 动作与权重从哪来

| 动作 | `robot.do` 名称 | 权重位置 | 说明 |
| --- | --- | --- | --- |
| 低头捡物 | `ground_pick` | 源码树 `firmware/policies/ground_pick/policy.onnx` | 内置相位脚本，约 2.8 秒 |
| 前滚翻 | `roulade` | 源码树 `policies/roulade/` | 3 秒模型，可连续 |
| 左脚踢球 | `kick_left` | 源码树 `policies/kick_left/` | 0.5 秒单次 |
| 右脚踢球 | `kick_right` | **仅在随包固件** `updates/Microduck-Robotd-FT6-R17.tar.gz` | 0.5 秒单次 |
| 坐下 / 站起 | `sit_toggle` | 源码树 `policies/sitstand/` | 坐姿是保持状态 |
| 装死 | `play_dead` | **仅在随包固件** | 约 5 秒后回行走 |
| 滑轮起身、蹲下、原地转、滑行 | `roller_*` | **仅在随包固件** | 仅滑轮模式 |
| 行走 / 零速保持 / 倒地恢复 | `walk` 槽 | 源码树 `policies/walk/` | 由摇杆驱动，不是一次性动作 |
| 13 个官方表情 | `emotion_<name>`、`emotion_silent_<name>` | 固件内置，无单独权重 | 点头 / 摇头等优先用它 |

- 六个策略权重直接在 Git 树里；`kick_right`、`play_dead`、四个滑轮模型只随固件包分发，安装清单见 [MODEL-PROVENANCE.md](../../microduck-kissqy-main/microduck-hd1910/docs/MODEL-PROVENANCE.md)。
- 许可不是统一的 Apache：作者自训权重按个人非商业使用，官方 / 第三方权重各自沿用其声明（见 [SOFTWARE-MODEL-RIGHTS.md](../../microduck-kissqy-main/microduck-hd1910/docs/SOFTWARE-MODEL-RIGHTS.md)）。
- 面板不写死菜单：清单来自 `robot.skills`，所以按钮永远等于当前固件**实际装了**的东西。

## 接口

两个动作用现有 `/api/control`（loopback、`X-Control-Token`、Origin 校验都沿用）：

```json
{ "action": "catalog", "client": "...", "seq": 1 }
→ { "accepted": true, "catalog": { "skills": [...], "built_in": [...], "expressions": [...] } }

{ "action": "action", "client": "...", "seq": 2,
  "intent": { "method": "robot.do", "params": { "skill": "ground_pick" } } }
→ { "accepted": true, "intent": "robot.do", "result": { ... robotd 的 IntentResult ... } }
```

`method` 白名单只有三条：`robot.do`（技能名 `[a-z][a-z0-9_]{1,63}`）、`robot.head`（四轴 ±π）、`robot.mouth`（0～1）。指令走既有的网页手柄 SSH 通道（`remote_input.py`），**不新增连接，也不新增 `robotd` 方法**。

## 安全边界

- **就绪判断不搬家**：`robotd` 是权威。策略未启用、还在回 HOME、模型未装，都由它拒绝，中控把原因原样显示（已知的英文拒绝在面板里翻成中文操作提示）。
- **不自动 HOME、不自动启用策略、不重放**被拒绝的动作——与 R154 的既有约定一致。
- **按钮不是手柄输入**：不设 `owner`、不设 `deadline`、不动别人正握着的摇杆意图；被拒绝的一次按键**不会**释放网页占用（`test_refusal_keeps_reason_and_does_not_release_held_intents`）。
- **与 AI 互斥**：AI 动作执行期间按钮被拒（`ai_input_owner` 非空），不给 AI 正在下发的动作插队。
- **实体手柄优先**：实体手柄接管时按钮被拒，提示“实体手柄已接管”。
- 清单读取是只读的，任何就绪状态下都可点“刷新清单”。

## 前端

- 面板位于左列“模拟手柄”之后：`#action-panel`（[index.html](../static/index.html)），逻辑在 [actions.js](../static/actions.js)，样式在 [action-panel.css](../static/action-panel.css)，由 [app.js](../static/app.js) 在每次快照渲染时更新。
- 就绪徽标直接说下一步：`先按 Start 回 HOME` → `再按 Start 进入保持` → `就绪`。
- 每个按钮的可用性在**每次渲染时**按 `capabilities` 重算：模型被换掉时按钮会变灰，而不是假装还能按。

## 验证与未验证

已做（本机，无实机）：

- `verification/test_action_panel_v261.py`：12 项 —— 一次性下发、拒绝保留原因且不释放占用、实体手柄接管、跨页占用、清单只读、8 类非法指令零下发、头 / 嘴归一化、Controller 转发不污染手柄状态、重复序号、AI 执行中拒绝、服务不兼容先拦。
- 本地 DOM 行为测试（jsdom，临时目录，不随包）：清单只读一次、按钮标签、点击只发一条精确 intent、静音表情保留自己的技能名、英文拒绝被翻译、未就绪全灰、未装模型禁用。
- 本地启动中控核对 `/api/control` 路由：无实机时返回“动作通道未确认，本次动作未重发”，符合预期，未发出任何动作。

未做，需实机确认：

- 各动作在真机上是否按预期完成、表情是否有声、与实体手柄同时按下时的仲裁、反复点击的观感。
- 没有做“按住走 / 松手停”：`robot.move` 有 500 ms deadman，需要 10 Hz 心跳，属于下一项工作。
- Windows 上 `verification/test_input157.py` 的 AF_UNIX 用例仍然失败，是既有的平台限制，与本改动无关。