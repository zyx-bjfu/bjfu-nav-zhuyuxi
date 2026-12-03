#pragma once
#include <behaviortree_cpp/behavior_tree.h>

// ---------------------------------------------------------------------------
// 三个条件节点。共同约定：
//   * 只做判断，不做动作，不产生副作用
//   * 端口取不到值 -> 打一行提示并返回 FAILURE（不抛异常、不崩）
//   * 黑板键：game_started(bool) / hp(int) / ammo(int)
// ---------------------------------------------------------------------------

// 是否已开赛。true -> SUCCESS
class IsGameStarted : public BT::ConditionNode
{
public:
  IsGameStarted(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<bool>("game_started", "裁判系统给出的开赛标志") };
  }

  BT::NodeStatus tick() override
  {
    auto v = getInput<bool>("game_started");
    if(!v)
    {
      std::cout << "[IsGameStarted] 缺少输入 game_started" << std::endl;
      return BT::NodeStatus::FAILURE;
    }
    return v.value() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// 血量是否偏低。hp < hp_threshold -> SUCCESS（注意方向：SUCCESS 表示“危险”）
class IsHpLow : public BT::ConditionNode
{
public:
  IsHpLow(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<int>("hp", "当前血量"),
             BT::InputPort<int>("hp_threshold", 100, "低于该血量视为危险") };
  }

  BT::NodeStatus tick() override
  {
    auto hp = getInput<int>("hp");
    auto th = getInput<int>("hp_threshold");
    if(!hp || !th)
    {
      std::cout << "[IsHpLow] 缺少输入 hp / hp_threshold" << std::endl;
      return BT::NodeStatus::FAILURE;
    }
    return (hp.value() < th.value()) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// 弹量是否充足。ammo >= ammo_threshold -> SUCCESS
class HasEnoughAmmo : public BT::ConditionNode
{
public:
  HasEnoughAmmo(const std::string& name, const BT::NodeConfig& config)
    : BT::ConditionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<int>("ammo", "当前弹量"),
             BT::InputPort<int>("ammo_threshold", 10, "低于该弹量视为无弹") };
  }

  BT::NodeStatus tick() override
  {
    auto am = getInput<int>("ammo");
    auto th = getInput<int>("ammo_threshold");
    if(!am || !th)
    {
      std::cout << "[HasEnoughAmmo] 缺少输入 ammo / ammo_threshold" << std::endl;
      return BT::NodeStatus::FAILURE;
    }
    return (am.value() >= th.value()) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};