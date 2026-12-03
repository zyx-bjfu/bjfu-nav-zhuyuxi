#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/xml_parsing.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>

#include "sentry_bt/conditions.hpp"
#include "sentry_bt/actions.hpp"

#include <sys/select.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

namespace fs = std::filesystem;

// 找 xml：优先命令行给的，其次几个常见相对位置
static fs::path findXml(int argc, char** argv)
{
  if(argc > 1)
  {
    return fs::path(argv[1]);
  }
  for(const char* p : { "bt_xml/sentry_tree.xml", "../../bt_xml/sentry_tree.xml",
                        "../bt_xml/sentry_tree.xml" })
  {
    if(fs::exists(p))
    {
      return fs::path(p);
    }
  }
  return {};
}

// 非阻塞读一行 stdin；没有输入就立刻返回 false，不卡住 tick
static bool readLineNonBlocking(std::string& out)
{
  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(STDIN_FILENO, &fds);
  timeval tv{ 0, 0 };
  if(select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv) > 0 && FD_ISSET(STDIN_FILENO, &fds))
  {
    if(std::getline(std::cin, out))
    {
      return true;
    }
  }
  return false;
}

static void printHelp()
{
  std::cout << "\n可用命令（输入后回车，随时可打断当前动作）:\n"
            << "  start        开赛\n"
            << "  stop         停赛\n"
            << "  hp <数字>    改血量，例如 hp 60\n"
            << "  ammo <数字>  改弹量，例如 ammo 0\n"
            << "  status       打印当前黑板\n"
            << "  q            退出\n" << std::endl;
}

int main(int argc, char** argv)
{
  const fs::path xml = findXml(argc, argv);
  if(xml.empty() || !fs::exists(xml))
  {
    std::cerr << "找不到行为树 xml。用法: sentry_main <path/to/sentry_tree.xml>" << std::endl;
    return 1;
  }

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<IsGameStarted>("IsGameStarted");
  factory.registerNodeType<IsHpLow>("IsHpLow");
  factory.registerNodeType<HasEnoughAmmo>("HasEnoughAmmo");
  factory.registerNodeType<GoToSupply>("GoToSupply");
  factory.registerNodeType<PatrolCenter>("PatrolCenter");
  factory.registerNodeType<DefendBase>("DefendBase");

  // 导出节点面板给 Groot2 用（Groot2 里 Import Models 选这个文件）
  const fs::path palette = xml.parent_path() / "sentry_nodes.xml";
  {
    std::ofstream ofs(palette);
    ofs << BT::writeTreeNodesModelXML(factory, false);
    ofs.close();
    std::cout << "节点面板已导出: " << palette.string() << std::endl;
  }

  auto bb = BT::Blackboard::create();
  bb->set("game_started", false);
  bb->set("hp", 400);
  bb->set("ammo", 50);

  BT::Tree tree = factory.createTreeFromFile(xml, bb);
  std::cout << "已加载行为树: " << xml.string() << std::endl;
  printHelp();

  bool running = true;
  BT::NodeStatus last = BT::NodeStatus::IDLE;
  unsigned long tick = 0;

  while(running)
  {
    std::string line;
    while(readLineNonBlocking(line))
    {
      std::istringstream ss(line);
      std::string cmd;
      ss >> cmd;
      if(cmd == "q")
      {
        running = false;
      }
      else if(cmd == "start")
      {
        bb->set("game_started", true);
        std::cout << "== 黑板: game_started = true" << std::endl;
      }
      else if(cmd == "stop")
      {
        bb->set("game_started", false);
        std::cout << "== 黑板: game_started = false" << std::endl;
      }
      else if(cmd == "hp")
      {
        int v = 0;
        if(ss >> v)
        {
          bb->set("hp", v);
          std::cout << "== 黑板: hp = " << v << std::endl;
        }
      }
      else if(cmd == "ammo")
      {
        int v = 0;
        if(ss >> v)
        {
          bb->set("ammo", v);
          std::cout << "== 黑板: ammo = " << v << std::endl;
        }
      }
      else if(cmd == "status")
      {
        std::cout << "== game_started=" << bb->get<bool>("game_started")
                  << " hp=" << bb->get<int>("hp")
                  << " ammo=" << bb->get<int>("ammo") << std::endl;
      }
      else if(!cmd.empty())
      {
        printHelp();
      }
    }

    const BT::NodeStatus s = tree.tickExactlyOnce();
    ++tick;
    if(s != last)
    {
      std::cout << "---- tick " << tick << " 树状态: " << BT::toStr(s) << std::endl;
      last = s;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  tree.haltTree();
  std::cout << "退出。" << std::endl;
  return 0;
}