#pragma once
#include <behaviortree_cpp/behavior_tree.h>

// ---------------------------------------------------------------------------
// 三个动作节点，都继承 BT::StatefulActionNode。
// 选它的理由： onStart / onRunning / onHalted 三段分明，
// 被上层 Reactive 控制节点打断时 onHalted 会被调用，
// 打断这件事在日志里看得见 —— 这正是第 7 周验收要看的东西。
// 本任务里不接真实导航，用打印 + 计次模拟“正在执行”。
// ---------------------------------------------------------------------------

class GoToSupply : public BT::StatefulActionNode
{
public:
  GoToSupply(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<int>("ticks", 5, "模拟走到补给区需要的 tick 数") };
  }

  BT::NodeStatus onStart() override
  {
    need_ = 5;
    if(auto t = getInput<int>("ticks"))
    {
      need_ = t.value();
    }
    done_ = 0;
    std::cout << ">>> [GoToSupply] 开始：血量低，中断当前动作去补给" << std::endl;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    ++done_;
    std::cout << "    [GoToSupply] 前往补给区 " << done_ << "/" << need_ << std::endl;
    if(done_ >= need_)
    {
      std::cout << "<<< [GoToSupply] 完成：已抵达补给区" << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    std::cout << "!!! [GoToSupply] 被打断，放弃前往补给区" << std::endl;
    done_ = 0;
  }

private:
  int need_ = 5;
  int done_ = 0;
};

class PatrolCenter : public BT::StatefulActionNode
{
public:
  PatrolCenter(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus onStart() override
  {
    n_ = 0;
    std::cout << ">>> [PatrolCenter] 开始：弹量充足，巡逻中心" << std::endl;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    ++n_;
    std::cout << "    [PatrolCenter] 巡逻中 " << n_ << std::endl;
    return BT::NodeStatus::RUNNING;   // 一直巡逻，等条件变化来打断
  }

  void onHalted() override
  {
    std::cout << "!!! [PatrolCenter] 被打断，停止巡逻（这一步就是“挨打能及时跑”）" << std::endl;
    n_ = 0;
  }

private:
  int n_ = 0;
};

class DefendBase : public BT::StatefulActionNode
{
public:
  DefendBase(const std::string& name, const BT::NodeConfig& config)
    : BT::StatefulActionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus onStart() override
  {
    n_ = 0;
    std::cout << ">>> [DefendBase] 开始：无弹，退回基地防守" << std::endl;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    ++n_;
    std::cout << "    [DefendBase] 守基地 " << n_ << std::endl;
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    std::cout << "!!! [DefendBase] 被打断，离开基地" << std::endl;
    n_ = 0;
  }

private:
  int n_ = 0;
};