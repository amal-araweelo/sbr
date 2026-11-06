/* Assignment 3 - notes on execution
NOTE: URL in assignment does not work: https://moveit.ros.org/documentation/source-code-api
1) In one terminal:
colcon build --packages-select asbr_moveit
colcon build --packages-select assignment3
ros2 launch assignment3 ur5e_robotiq.launch.py

2) In another terminal:
ros2 bag play -l bugatti

3) In a third terminal - only display ERROR (level 40)
ros2 service call /controller_manager/set_logger_levels rcl_interfaces/srv/SetLoggerLevels "{levels: [{name: 'controller_manager', level: 40}]}"
*/



#include "assignment3_context.hpp"
#include <moveit/planning_scene/planning_scene.h>

ASBRContext::ASBRContext( const moveit::core::RobotModelConstPtr& robotmodel,
			  const std::string& name, 
			  const std::string& group ):
  planning_interface::PlanningContext( name, group ),
  robotmodel( robotmodel ){}

ASBRContext::~ASBRContext(){}

bool ASBRContext::state_collides( const vertex& q ) const {

  // create a robot state
  moveit::core::RobotState robotstate( robotmodel );
  robotstate.setJointGroupPositions( "ur5e", q );

  std::vector<double> qr(5, 0.8);
  robotstate.setJointGroupPositions( "robotiq", qr );
  
  if( getPlanningScene()->isStateColliding( robotstate, "manipulator", false ) )
    { return true; }
  else
    { return false; }
  
}

ASBRContext::vertex ASBRContext::interpolate( const ASBRContext::vertex& qA, 
					      const ASBRContext::vertex& qB, 
					      double t ){

  ASBRContext::vertex qt( qA.size(), 0.0 );
  for( std::size_t i=0; i<qt.size(); i++ )
    { qt[i] = ( 1.0 - t )*qA[i] + t*qB[i]; }
  return qt;

}

ASBRContext::index ASBRContext::select_config_from_tree( const std::vector<ASBRContext::weight>& w ){
  ASBRContext::index i=0; // fall back

  // Calculate total sum of all weights in the tree: w(q)
  double total_weight=0.0;
  for (weight wt :w) {
    total_weight+=wt;
  }

  if (total_weight > 0.0){
    // Genarate random number between 0.0 and w(q)
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<double> dis(0.0,total_weight);
    double rd_num = dis(gen);

    // Select vertex based on its accumulated weight
    double cumulative_sum=0.0;
    for (index j=0; j <w.size(); j++) {
      cumulative_sum += w[j];
      if (cumulative_sum >= rd_num) {
        i=j;                         
        break;
      }
    }
  }
  return i;
}

ASBRContext::vertex ASBRContext::sample_nearby( const ASBRContext::vertex& q ){
  ASBRContext::vertex q_rand=q;

  // Genarate random number from normal distribution N(0, std^2)
  std::random_device rd;
  std::mt19937 gen(rd());
  std::normal_distribution<double> dist(0.0,0.3); // TUNE 

  // Add the random offset to every joint in configuration
  // TODO: add joint limits
  for (index i=0; i<q.size(); ++i) {
    q_rand[i]+= dist(gen);
  }
  return q_rand;
}

ASBRContext::index ASBRContext::find_nearest_configuration( const std::vector<ASBRContext::vertex>& V,
							    const ASBRContext::vertex& q ){
  index imin = 0; // Fall back
  // Minimum distance to any configuration so far
  double min_dist =std::numeric_limits<double>::max(); // maximum double

  // Find the configuration nearest to q
  for (index i = 0; i <V.size(); i++) { // loop through all vertices
    double dist_sq = 0.0;     

    // Calculate squared distance in joint configuration space
    for (index j=0; j<q.size(); j++){  
      double diff = (V[i][j]-q[j]);
      dist_sq += diff*diff;             // accumulated squared error
    }

    // Save index of the closest configuration so far
    if (dist_sq <min_dist){
      min_dist =dist_sq;
      imin = i; 
    }
  }
  return imin;
}

bool ASBRContext::is_local_path_collision_free( const ASBRContext::vertex& q,
						const ASBRContext::vertex& q_rand ){
  // Number of checkpoints
  int num_steps=100; // tested 10, 20, 50, 
                     // with 100 it rarely fails
  
  // Loop through each checkpoint
  for (int i = 1; i <= num_steps; i++) { // starting at 1, because we know 0 is collisionfree
      double t = static_cast<double>(i)/num_steps; //percentage of the way we are
      vertex q_interpolated =interpolate(q,q_rand,t); //find exact joint angles
      // Check if robot collides
      if (state_collides(q_interpolated)) {
          return false; // Collision found
      }
  }
  return true; // Path is clear
}


ASBRContext::path ASBRContext::search_path( const std::vector<vertex>& V,
					    const std::vector<index> parent,
					    const index& idx_init,
					    const index& idx_goal ){

  ASBRContext::path P;
  index idx_current=idx_goal;

  // Go from goal to root using parents
  while (idx_current!=idx_init) {
      P.push_back(V[idx_current]);
      idx_current=parent[idx_current];
  }

  // Add the idx_init configuration
  P.push_back(V[idx_init]);

  // Reverse so the path goes from start->goal
  std::reverse(P.begin(),P.end());

  return P;
}

// Note: I attempt to connect the two trees using the last stored vertex of each tree and its nearest
// neighbor in the opposite tree. This does not check every possible connection between the trees,
// but it gives us two connection attempts per iter.
ASBRContext::path ASBRContext::est( const ASBRContext::vertex& q_init,
				    const ASBRContext::vertex& q_goal ){
  ASBRContext::path P;

  // If goal or initial configuration is in collision with object, return empty path
  if (state_collides(q_init)||state_collides(q_goal)) {
      std::cout << "EST: Start or goal is in collision already."<<std::endl;
      return P;
  }

  // Tree A (rooted at q_init)
  std::vector<vertex> V_A;
  std::vector<index> parent_A;
  std::vector<weight> w_A;

  // Tree B (rooted at q_goal)
  std::vector<vertex> V_B;
  std::vector<index> parent_B;
  std::vector<weight> w_B;
  
  // Initialize tree A
  V_A.push_back(q_init);
  parent_A.push_back(0);
  w_A.push_back(1.0); // deg(q_init)=0 intially

  // Initialize tree B
  V_B.push_back(q_goal);
  parent_B.push_back(0); 
  w_B.push_back(1.0); // deg(q_qoal)=0 intially


  int max_iter=15000; // TUNE 

  // Expand both trees until a solution is found
  for (int iter = 0; iter<max_iter;iter++){

    // Select a vertex from Tree A and sample a nearby configuration
    index idx_A=select_config_from_tree(w_A); // select a vertex from Tree A
    vertex q_near_A=V_A[idx_A];               // get joint angles stored at idx_A
    vertex q_rand_A=sample_nearby(q_near_A);  // generate nearby configuration
    
    // Add the new configuration if the branch is collision free
    if (!state_collides(q_rand_A) &&is_local_path_collision_free(q_near_A,q_rand_A)) {
      V_A.push_back(q_rand_A);
      parent_A.push_back(idx_A);
      w_A.push_back(0.5);                      // new vertex has exatcly 1 parent
      update_node_weight(parent_A, w_A, idx_A);// update the weight of the parent
    }
    // Select a vertex from Tree B and sample a nearby configuration
    index idx_B=select_config_from_tree(w_B);
    vertex q_near_B=V_B[idx_B];
    vertex q_rand_B=sample_nearby(q_near_B);

    // Add the new configuration if the branch is collision free
    if (!state_collides(q_rand_B) &&is_local_path_collision_free(q_near_B,q_rand_B)) {
      V_B.push_back(q_rand_B);
      parent_B.push_back(idx_B);
      w_B.push_back(0.5);
      update_node_weight(parent_B, w_B, idx_B);
    }

    // Attempt connection from tree A to tree B
    index nearest_idx_B=find_nearest_configuration(V_B,V_A.back());

    if (is_local_path_collision_free(V_A.back(),V_B[nearest_idx_B])) {
        path path_A=search_path(V_A,parent_A,0,V_A.size()-1);
        path path_B=search_path(V_B,parent_B,0,nearest_idx_B);
        std::reverse(path_B.begin(),path_B.end());
        path_A.insert(path_A.end(),path_B.begin(),path_B.end());
        return path_A;
    }

    // Attempt connection from tree B to tree A
    index nearest_idx_A=find_nearest_configuration(V_A,V_B.back());

    if (is_local_path_collision_free(V_A[nearest_idx_A],V_B.back())) {
        path path_A=search_path(V_A,parent_A,0,nearest_idx_A);
        path path_B=search_path(V_B,parent_B,0,V_B.size()-1);

        std::reverse(path_B.begin(),path_B.end());
        path_A.insert(path_A.end(),path_B.begin(),path_B.end());
        return path_A;
    }
    // todo: remove
    if (iter%100==0) {
    std::cout << "Iteration " <<iter
              << " |  Tree A : "<<V_A.size()
              << " |  Tree B : "<<V_B.size()
              << std::endl;
    }
  }
  return P;
}

// Helper to calculate degree and update weight for a specific node index
void ASBRContext::update_node_weight(const std::vector<ASBRContext::index>& parent, std::vector<ASBRContext::weight>& w, ASBRContext::index node_idx) {
    int degree=0;

    // Count the children connected to the node
    for (index i=0; i<parent.size();i++) {
        if (i != node_idx && parent[i]==node_idx) {
            degree++;
        }
    }
    // Include the node's connection to its own parent if it's not the root
    if (node_idx!=0) {
        degree++; 
    }
    //Calculate weight: w(q)=1/(1+deg(q))
    w[node_idx] = 1.0 / (1.0 + static_cast<double>(degree));
}

void ASBRContext::solve( planning_interface::MotionPlanResponse &res ){
  // This is mainly for convenience.
  std::vector<double> qstart, qfinal;

  for( size_t i=0; i<6; i++ ){
    qfinal.push_back(request_.goal_constraints[0].joint_constraints[i].position);
    qstart.push_back(request_.start_state.joint_state.position[i]);
  }
  
  // start the timer
  rclcpp::Clock clock;
  rclcpp::Time t1 = clock.now();
  path P = est( qstart, qfinal );
  // end the timer
  rclcpp::Time t2 = clock.now();

  std::cout << "Your path has length " << P.size() << std::endl;

  // NOTE: I added this so I don't have to relaunch every time my planner fails
  // https://docs.ros.org/en/jazzy/p/moveit_msgs/msg/MoveItErrorCodes.html
  if (P.empty()) {
      std::cerr << "EST failed: no collision free path found"<<std::endl;
      res.error_code.val=moveit_msgs::msg::MoveItErrorCodes::PLANNING_FAILED;
      return;
  }
  // The rest is to fill in the animation.
  moveit::core::RobotState robotstate( robotmodel );
  robotstate.setJointGroupPositions( "ur5e", qstart );

  std::vector<double> qr(5, 0.8);
  robotstate.setJointGroupPositions( "robotiq", qr );

  res.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(robotmodel, "ur5e");
  for( std::size_t i=1; i<P.size(); i++ ){
    for( double t=0.0; t<=1.0; t+=0.01 ){
      vertex q = interpolate( P[i-1], P[i], t );
      robotstate.setJointGroupPositions( "ur5e", q );
      res.trajectory->addSuffixWayPoint( robotstate, 0.1 );
    }
  }

  //
  rclcpp::Duration planning_time = t2-t1;
  res.planning_time = planning_time.seconds();
  res.error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  
}

void ASBRContext::solve( planning_interface::MotionPlanDetailedResponse& )
{}

void ASBRContext::clear(){}

bool ASBRContext::terminate(){return true;}
