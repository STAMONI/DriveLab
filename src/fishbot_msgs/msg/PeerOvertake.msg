# 一、超车协商：每辆车各发一份"我此刻在协商里是什么角色"到 /peers/overtake。
# 订阅方按 robot_id 合并各车状态（和 /peers/poses 的"各发各的"是同一套思路）。
# 规则：一般由后车发起超车；被超的车减速、保持车道让行；让行超时缓慢加速。

std_msgs/Header header

# 发布者 id（必须和 /peers/poses 里的 robot_id 一致，否则对不上）
string robot_id

# 本车此刻的角色，取值只有这四个：
#   idle        正常行驶，没在协商
#   requesting  我是后车，正在请求超车（target_id = 想超的那辆前车）
#   yielding    我是前车，正在减速让后车超（target_id = 请求超车的后车）
#   overtaking  我是后车，前车已让行，正在超（target_id = 前车）
string state

# 交互对象 id（idle 时为空字符串）
string target_id

# 本车作为后车发起的请求序号，每次重新发起 +1。
# 让行方/被超方可以拿它区分"这是不是同一个请求"，避免旧请求反复触发。
uint32 request_id

# 本车当前的速度上限比例：1.0 = 不限速；让行时 < 1。
# 注意 state=idle 时也可能 < 1（让行超时后正在缓慢加速回来）。
float32 speed_scale

# 让行还剩多少秒（只有 yielding 时有意义，0 表示没在让）
float32 yield_remaining_s