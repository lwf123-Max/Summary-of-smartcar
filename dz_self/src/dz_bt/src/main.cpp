#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <dz_bt/MsgCenter.hpp>
#include <dz_bt/attackEnemy.hpp>
#include <dz_bt/collect.hpp>
#include <dz_bt/dzNode.hpp>
#include <dz_bt/goal.hpp>
#include <dz_bt/navNode.hpp>
// #include <behaviortree_cpp/loggers/bt_file_logger_v2.h>
#include <dz_bt/movingTarget.hpp>
#include <dz_bt/raceTestNode.hpp>
#include <dz_bt/strategy.hpp>
#include <dz_bt/testNode.hpp>
// #include <dz_bt/chaseEnemy.hpp>

// 注册自定义节点
void registerNodes(BT::BehaviorTreeFactory& factory, MsgCenter* msgCenter_ptr_)
{
    // BT library
    factory.registerNodeType<BT::DelayNode>("delay");
    // collect.hpp
    factory.registerNodeType<IdentifyMaterial>("IdentifyMaterial", msgCenter_ptr_);
    factory.registerNodeType<IdentifyNumber>("IdentifyNumber", msgCenter_ptr_);
    factory.registerNodeType<PTZRotationRough>("PTZRotationRough", msgCenter_ptr_);
    factory.registerNodeType<PTZRotationRoughEnemy>("PTZRotationRoughEnemy", msgCenter_ptr_);
    factory.registerNodeType<PTZRotationSlight>("PTZRotationSlight", msgCenter_ptr_);
    factory.registerNodeType<PTZback>("PTZback", msgCenter_ptr_);
    factory.registerNodeType<PTZRelease>("PTZRelease", msgCenter_ptr_);
    factory.registerNodeType<PTZTakeover>("PTZTakeover", msgCenter_ptr_);
    factory.registerNodeType<ZeroMaterial>("ZeroMaterial", msgCenter_ptr_);
    factory.registerNodeType<DetectEnemyMaterial>("DetectEnemyMaterial", msgCenter_ptr_);
    factory.registerNodeType<IsEnlarge>("IsEnlarge", msgCenter_ptr_);
    // navNode.hpp
    factory.registerNodeType<SelfSetGoal2Base>("SelfSetGoal2Base", msgCenter_ptr_);
    factory.registerNodeType<EnemySetGoal2Base>("EnemySetGoal2Base", msgCenter_ptr_);
    factory.registerNodeType<ClearCostmap>("ClearCostmap", msgCenter_ptr_);
    factory.registerNodeType<Navigate>("Navigate", msgCenter_ptr_);
    factory.registerNodeType<SendGoalPoint>("SendGoalPoint", msgCenter_ptr_);
    factory.registerNodeType<Park>("Park", msgCenter_ptr_);
    factory.registerNodeType<CheckForException>("CheckForException", msgCenter_ptr_);
    factory.registerNodeType<ChangeGoal>("ChangeGoal", msgCenter_ptr_);
    factory.registerNodeType<ChangeEnemyGoal>("ChangeEnemyGoal", msgCenter_ptr_);
    factory.registerNodeType<InterruptGoalNavigate>("InterruptGoalNavigate", msgCenter_ptr_);
    factory.registerNodeType<RecoveryNode>("RecoveryNode", msgCenter_ptr_);
    factory.registerNodeType<PatrolInit>("PatrolInit", msgCenter_ptr_);
    factory.registerNodeType<SwitchToNext>("SwitchToNext", msgCenter_ptr_);
    factory.registerNodeType<NavigateCollect>("NavigateCollect", msgCenter_ptr_);
    // utils.hpp
    factory.registerNodeType<Loop>("Loop");
    factory.registerNodeType<SequenceWithFallback>("SequenceWithFallback");
    factory.registerNodeType<LoopUntilSuccess>("LoopUntilSuccess", msgCenter_ptr_);
    factory.registerNodeType<InputFourPoints>("InputFourPoints", msgCenter_ptr_);
    factory.registerNodeType<RececiveJudgePoints>("RececiveJudgePoints", msgCenter_ptr_);
    factory.registerNodeType<InputSinglePoint>("InputSinglePoint", msgCenter_ptr_);
    factory.registerNodeType<WaitForStart>("WaitForStart", msgCenter_ptr_);
    factory.registerNodeType<FigureElapsed>("FigureElapsed", msgCenter_ptr_);
    factory.registerNodeType<NoRunFight>("NoRunFight", msgCenter_ptr_);
    // dzNode.hpp
    factory.registerNodeType<StartTiming>("StartTiming", msgCenter_ptr_);
    // attackEnemy.hpp
    factory.registerNodeType<AttackEnemy>("AttackEnemy", msgCenter_ptr_);
    factory.registerNodeType<IsTrackEnemyRequired>("IsTrackEnemyRequired", msgCenter_ptr_);
    factory.registerNodeType<StartAWM>("StartAWM", msgCenter_ptr_);
    factory.registerNodeType<DetectionAttack>("DetectionAttack", msgCenter_ptr_);
    factory.registerNodeType<BeatBack>("BeatBack", msgCenter_ptr_);
    factory.registerNodeType<CalculateEnemyPosition>("CalculateEnemyPosition", msgCenter_ptr_);
    factory.registerNodeType<InspectSite>("InspectSite", msgCenter_ptr_);
    factory.registerNodeType<AttackEnemyStateMachine>("AttackEnemyStateMachine", msgCenter_ptr_);
    factory.registerNodeType<DetectEnemyVisibility>("DetectEnemyVisibility", msgCenter_ptr_);
    factory.registerNodeType<Stop2Shot>("Stop2Shot", msgCenter_ptr_);
    factory.registerNodeType<SendGoalPointEnemy>("SendGoalPointEnemy", msgCenter_ptr_);
    // movingTarget.hpp
    factory.registerNodeType<ChangeGoal2MovingTarget>("ChangeGoal2MovingTarget", msgCenter_ptr_);
    factory.registerNodeType<TargetStop>("TargetStop", msgCenter_ptr_);
    factory.registerNodeType<CameraAimAtTarget>("CameraAimAtTarget", msgCenter_ptr_);
    factory.registerNodeType<IsShootTargetRequired>("IsShootTargetRequired", msgCenter_ptr_);
    factory.registerNodeType<ShootMovingTarget>("ShootMovingTarget", msgCenter_ptr_);
    // testNode.hpp
    factory.registerNodeType<TestLightDet>("TestLightDet", msgCenter_ptr_);
    factory.registerNodeType<MaterialNumber>("MaterialNumber", msgCenter_ptr_);
    factory.registerNodeType<WhileTrue>("WhileTrue", msgCenter_ptr_);
    // factory.registerNodeType<testStrategy>("testStrategy", msgCenter_ptr_);
    // strategy.hpp
    factory.registerNodeType<classifyMaterialType>("classifyMaterialType", msgCenter_ptr_);
    factory.registerNodeType<CollectSelfMaterial>("CollectSelfMaterial", msgCenter_ptr_);
    factory.registerNodeType<calculateDiffScore>("calculateDiffScore", msgCenter_ptr_);
    factory.registerNodeType<Gimbal2OtherSide>("Gimbal2OtherSide", msgCenter_ptr_);
    factory.registerNodeType<CollectEnemyMaterial>("CollectEnemyMaterial", msgCenter_ptr_);
    // factory.registerNodeType<OvertimeStrike>("OvertimeStrike", msgCenter_ptr_);
    factory.registerNodeType<TargetGoal>("TargetGoal", msgCenter_ptr_);
    // raceTestNode.hpp
    factory.registerNodeType<PrintStringNode>("PrintStringNode", msgCenter_ptr_);
    factory.registerNodeType<TestMaterialAndNumber>("TestMaterialAndNumber", msgCenter_ptr_);
    factory.registerNodeType<TestLightAndCar>("TestLightAndCar", msgCenter_ptr_);
}

int main(int argc, char* argv[])
{
    ros::init(argc, argv, "bt_tree");
    // 在栈上创建 MsgCenter（自动管理生命周期）
    MsgCenter msgCenter;

    BT::BehaviorTreeFactory factory;
    registerNodes(factory, &msgCenter); // 传递指针

    std::string file_name = msgCenter.params_server->getParameter<std::string>("bt_file", "main_5");
    std::string full_name = std::string("/home/duzhong/dzacs/src/dz_bt/xml/") + file_name + std::string(".xml");
    std::cout << argc << std::endl;
    if (argc > 1)
    {
        // 参数任意,启动测试的树
        full_name = std::string("/home/duzhong/dzacs/src/dz_bt/xml/race_test.xml");
    }

    auto tree = factory.createTreeFromFile(full_name);

    BT::Groot2Publisher publisher(tree, 2000);
    // 记录日志
    // BT::FileLogger2 logger_file(tree, "/home/duzhong/dzacs/log/bt_trace.btlog");
    // 运行行为树
    tree.tickWhileRunning();
    // 显式停止行为树（确保所有节点停止）
    // tree.haltTree();
    // 不需要手动删除 msgCenter（栈对象自动销毁）
    return 0;
}