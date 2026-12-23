#ifdef SENTRY_BT4
#include <behaviortree_cpp/bt_factory.h>
#else
#include <behaviortree_cpp_v3/bt_factory.h>
#endif
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sentry_interfaces/msg/tactical_state.hpp>
#include <sentry_interfaces/msg/tactical_intent.hpp>
#include <sentry_interfaces/msg/safety_status.hpp>
#include <sentry_interfaces/msg/localization_status.hpp>
#include <sentry_interfaces/msg/strategy_state.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
using Clock=std::chrono::steady_clock;
using Input=sentry_interfaces::msg::TacticalState;
struct Engine {
  Input input; bool fresh=false, localized=false, motion=false, fire=false;
  std::string safety="SAFE_STOP",task="SAFE_STOP";bool recover=false;
  bool allow_operator_goal=false;
  bool strategy_fresh=false,strategy_goal_valid=false;double strategy_goal_age_s=0.;std::string strategy_route_key;
  double hp_low=.30,hp_high=.75;int ammo_low=20,ammo_high=50;
  double defend_hold_s=2.0;Clock::time_point defend_hold_until_{};
  BT::BehaviorTreeFactory factory;BT::Tree tree;
  explicit Engine(const std::string& xml) {
    auto condition=[this](const std::string& name,std::function<bool()> f){factory.registerSimpleCondition(name,[f](BT::TreeNode&){return f()?BT::NodeStatus::SUCCESS:BT::NodeStatus::FAILURE;});};
    condition("TransportBad",[this]{return !fresh;});
    condition("NotPlaying",[this]{return !input.match_active||!input.alive||input.hp_ratio<=0;});
    condition("LocalizationLost",[this]{return !localized;});
    condition("Interlock",[this]{return !motion||safety!="NORMAL";});
    condition("ResourcesLow",[this]{return recover;});
    condition("OperatorGoal",[this]{return allow_operator_goal&&input.operator_goal_valid&&std::isfinite(input.operator_goal_age_s)&&input.operator_goal_age_s>=0&&input.operator_goal_age_s<1.;});
    condition("StrategyGoal",[this]{return strategy_fresh&&strategy_goal_valid&&std::isfinite(strategy_goal_age_s)&&strategy_goal_age_s>=0&&strategy_goal_age_s<.5&&!strategy_route_key.empty();});
    condition("BaseThreat",[this]{
      const auto now=Clock::now();
      if(input.base_threat){
        defend_hold_until_=now+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(defend_hold_s));
        return true;
      }
      return now<defend_hold_until_;
    });
    condition("NeedsTunnel",[this]{return input.tunnel_required;});
    condition("PursueValid",[this]{return input.pursue_valid&&std::isfinite(input.pursue_target_x_m)&&std::isfinite(input.pursue_target_y_m);});
    condition("EnemyValid",[this]{return input.target_tracking&&std::isfinite(input.target_age_s)&&input.target_age_s>=0&&input.target_age_s<.3&&std::isfinite(input.target_confidence)&&input.target_confidence>=.7&&input.target_confidence<=1&&std::isfinite(input.target_range_m)&&input.target_range_m>=.5&&input.target_range_m<=8.;});
    condition("Always",[]{return true;});
    factory.registerSimpleAction("Select",[this](BT::TreeNode& n){task=n.getInput<std::string>("task").value();if(task=="RECOVER")task=input.supply_available?(input.at_supply?"SUPPLY_WAIT":"RESUPPLY"):"RETREAT";if(task=="TUNNEL_APPROACH"&&!input.tunnel_route_confirmed)task="HOLD_TUNNEL";return BT::NodeStatus::SUCCESS;},{BT::InputPort<std::string>("task")});
    tree=factory.createTreeFromFile(xml);
  }
  void tick(){
    if(fresh){
      if(!input.match_active||!input.alive)recover=false;
      else {
      if(input.hp_ratio<=hp_low||input.ammo_remaining<=ammo_low)recover=true;
      if(input.at_supply&&input.hp_ratio>=hp_high&&input.ammo_remaining>=ammo_high)recover=false;
      }
    }
#ifdef SENTRY_BT4
    tree.tickOnce();
#else
    tree.tickRoot();
#endif
  }
  bool nav()const{return task=="PATROL"||task=="RESUPPLY"||task=="RETREAT"||task=="DEFEND"||task=="OPERATOR_GOAL"||task=="TUNNEL_APPROACH"||task=="PURSUE"||task=="STRATEGY_GOAL";}
  bool fire_allowed()const{return fresh&&localized&&motion&&safety=="NORMAL"&&fire&&task=="ENGAGE"&&input.aim_ready&&input.fire_solution_valid&&!input.heat_blocked&&!input.ally_in_line_of_fire&&input.ammo_remaining>0;}
};
class Decision:public rclcpp::Node{
 Engine engine_;Input input_;sentry_interfaces::msg::SafetyStatus safety_;sentry_interfaces::msg::LocalizationStatus loc_;
 Clock::time_point state_at_{},safe_at_{},loc_at_{};uint64_t seq_=0;
 rclcpp::Subscription<Input>::SharedPtr state_sub_;
 rclcpp::Subscription<sentry_interfaces::msg::SafetyStatus>::SharedPtr safe_sub_;
 rclcpp::Subscription<sentry_interfaces::msg::LocalizationStatus>::SharedPtr loc_sub_;
 rclcpp::Subscription<sentry_interfaces::msg::StrategyState>::SharedPtr strategy_sub_;sentry_interfaces::msg::StrategyState strategy_;Clock::time_point strategy_at_{};
 rclcpp::Publisher<sentry_interfaces::msg::TacticalIntent>::SharedPtr pub_;rclcpp::TimerBase::SharedPtr timer_;
 bool current(const std_msgs::msg::Header& h){double age=(now()-rclcpp::Time(h.stamp)).seconds();return age>=0&&age<.5;}
 public:Decision():Node("tactical_tree"),engine_(ament_index_cpp::get_package_share_directory("sentry_decision")+"/trees/rmul_3v3.xml"){
   engine_.hp_low=declare_parameter("hp_retreat_ratio",.30);engine_.hp_high=declare_parameter("hp_recover_ratio",.75);
   engine_.ammo_low=declare_parameter("ammo_resupply",20);engine_.ammo_high=declare_parameter("ammo_recover",50);
   engine_.defend_hold_s=declare_parameter("defend_hold_s",2.0);
   const bool match_mode=declare_parameter("match_mode",true);engine_.allow_operator_goal=!match_mode;
   RCLCPP_INFO(get_logger(),"match_mode=%s; operator_goal=%s",match_mode?"true":"false",engine_.allow_operator_goal?"enabled":"disabled");
   if(!(0<engine_.hp_low&&engine_.hp_low<engine_.hp_high&&engine_.hp_high<=1&&engine_.ammo_low>=0&&engine_.ammo_high>engine_.ammo_low))throw std::invalid_argument("invalid recovery hysteresis");
   if(!std::isfinite(engine_.defend_hold_s)||engine_.defend_hold_s<0)throw std::invalid_argument("invalid defend_hold_s");
   state_sub_=create_subscription<Input>("tactical/state",10,[this](Input::SharedPtr m){input_=*m;state_at_=Clock::now();});
   safe_sub_=create_subscription<sentry_interfaces::msg::SafetyStatus>("safety/status",10,[this](sentry_interfaces::msg::SafetyStatus::SharedPtr m){safety_=*m;safe_at_=Clock::now();});
   loc_sub_=create_subscription<sentry_interfaces::msg::LocalizationStatus>("localization/status",10,[this](sentry_interfaces::msg::LocalizationStatus::SharedPtr m){loc_=*m;loc_at_=Clock::now();});
   strategy_sub_=create_subscription<sentry_interfaces::msg::StrategyState>("strategy/state",10,[this](sentry_interfaces::msg::StrategyState::SharedPtr m){strategy_=*m;strategy_at_=Clock::now();});
   pub_=create_publisher<sentry_interfaces::msg::TacticalIntent>("tactical/intent",10);
   timer_=create_wall_timer(std::chrono::milliseconds(100),[this]{
     auto fresh=[](Clock::time_point t){return std::chrono::duration<double>(Clock::now()-t).count()<.5;};
     engine_.input=input_;engine_.fresh=fresh(state_at_)&&fresh(safe_at_)&&fresh(loc_at_)&&current(input_.header)&&current(safety_.header)&&current(loc_.header)&&input_.source_version==1&&safety_.source_version==1&&loc_.source_version==1&&input_.valid&&std::isfinite(input_.hp_ratio)&&input_.hp_ratio>=0&&input_.hp_ratio<=1;
     engine_.localized=loc_.tracking_ok&&!loc_.relocalizing;engine_.safety=safety_.state;engine_.motion=safety_.motion_permitted;engine_.fire=safety_.fire_permitted;
     engine_.strategy_fresh=fresh(strategy_at_)&&current(strategy_.header)&&strategy_.source_version==1&&strategy_.valid;engine_.strategy_goal_valid=strategy_.strategy_goal_valid;engine_.strategy_goal_age_s=strategy_.strategy_goal_age_s;engine_.strategy_route_key=strategy_.strategy_goal_route_key;
     engine_.tick();
     sentry_interfaces::msg::TacticalIntent m;m.header.stamp=now();m.header.frame_id=engine_.task=="PURSUE"?input_.header.frame_id:"map";m.source_version=1;m.sequence=seq_++;m.task=engine_.task;m.route_key=engine_.task=="STRATEGY_GOAL"?engine_.strategy_route_key:m.task;m.reason="Reactive priority: "+m.task;m.valid_for_s=.3;m.navigation_requested=engine_.fresh&&engine_.nav();m.fire_permitted=engine_.fire_allowed();
     if(engine_.task=="PURSUE"){m.target_id=input_.pursue_target_id;m.target_x_m=input_.pursue_target_x_m;m.target_y_m=input_.pursue_target_y_m;}
     pub_->publish(m);
   });
 }
};
int scenarios(const std::string& xml){
 Engine e(xml);e.allow_operator_goal=true;e.defend_hold_s=0;int count=0;
 auto expect=[&](const std::string& task){e.tick();++count;if(e.task!=task)throw std::runtime_error("expected "+task+", got "+e.task);};
 expect("SAFE_STOP");e.fresh=true;e.input.valid=true;e.input.hp_ratio=1;e.input.ammo_remaining=100;e.localized=true;e.motion=true;e.safety="NORMAL";
 expect("HOLD");e.input.match_active=true;e.input.alive=true;expect("PATROL");
 e.input.target_tracking=true;e.input.target_age_s=.1;e.input.target_confidence=.9;e.input.target_range_m=2;expect("ENGAGE");
 e.fire=true;if(e.fire_allowed())throw std::runtime_error("missing aim solution permitted fire");e.input.aim_ready=true;e.input.fire_solution_valid=true;if(!e.fire_allowed())throw std::runtime_error("engagement permit missing");e.input.ally_in_line_of_fire=true;if(e.fire_allowed())throw std::runtime_error("friendly-fire interlock failed");e.input.ally_in_line_of_fire=false;
 e.input.base_threat=true;expect("DEFEND");e.input.hp_ratio=.2;e.input.supply_available=true;expect("RESUPPLY");
 e.input.hp_ratio=.5;expect("RESUPPLY");e.input.at_supply=true;expect("SUPPLY_WAIT");e.input.hp_ratio=.8;expect("DEFEND");
 e.input.base_threat=false;e.input.operator_goal_valid=true;e.input.operator_goal_age_s=.1;expect("OPERATOR_GOAL");e.input.operator_goal_age_s=2;e.input.target_age_s=2;expect("PATROL");
 e.input.tunnel_required=true;expect("HOLD_TUNNEL");e.input.tunnel_route_confirmed=true;expect("TUNNEL_APPROACH");e.safety="PASS_TUNNEL";expect("WAIT_INTERLOCK");
 e.localized=false;expect("RELOCALIZE");e.fresh=false;expect("SAFE_STOP");
 e.fresh=true;e.localized=true;e.safety="NORMAL";e.input.hp_ratio=.2;e.input.supply_available=false;expect("RETREAT");
 e.input.match_active=false;expect("HOLD");if(e.recover)throw std::runtime_error("match reset kept resource latch");
 e.input.match_active=true;e.input.hp_ratio=1.;e.input.ammo_remaining=100;e.input.at_supply=false;e.input.tunnel_required=false;e.input.target_tracking=false;e.input.operator_goal_valid=false;expect("PATROL");
 e.input.operator_goal_valid=true;e.input.operator_goal_age_s=.1;e.allow_operator_goal=false;expect("PATROL");
 e.allow_operator_goal=true;expect("OPERATOR_GOAL");e.input.operator_goal_valid=false;expect("PATROL");
 e.strategy_fresh=true;e.strategy_goal_valid=true;e.strategy_goal_age_s=.1;e.strategy_route_key="STRATEGY_GOAL";expect("STRATEGY_GOAL");
 e.strategy_goal_age_s=.6;expect("PATROL");
 e.strategy_goal_age_s=.1;e.strategy_goal_valid=false;expect("PATROL");
 e.input.pursue_target_id=7;e.input.pursue_target_x_m=1.;e.input.pursue_target_y_m=2.;e.input.pursue_valid=true;expect("PURSUE");
 e.input.pursue_target_x_m=std::numeric_limits<float>::quiet_NaN();expect("PATROL");
 e.input.pursue_target_x_m=1.;e.strategy_fresh=true;e.strategy_goal_valid=true;e.strategy_goal_age_s=.1;e.strategy_route_key="STRATEGY_GOAL";expect("PURSUE");
 e.input.pursue_valid=false;expect("STRATEGY_GOAL");
 e.strategy_goal_valid=false;expect("PATROL");
 e.defend_hold_s=.05;e.input.base_threat=true;expect("DEFEND");
 e.input.base_threat=false;expect("DEFEND");
 std::this_thread::sleep_for(std::chrono::milliseconds(80));expect("PATROL");
 std::cout<<"PASS: "<<count<<" tactical scenarios plus firing interlock checks\n";return 0;
}
int main(int argc,char**argv){try{
 if(argc==3&&std::string(argv[1])=="--self-test")return scenarios(argv[2]);
 rclcpp::init(argc,argv);auto node=std::make_shared<Decision>();rclcpp::spin(node);rclcpp::shutdown();return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
