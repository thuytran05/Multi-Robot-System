export interface RobotTelemetry {
  robot_id: string;
  robot_profile: string;
  state: string;
  x: number;
  y: number;
  yaw: number;
  linear_vel: number;
  angular_vel: number;
  battery_pct: number;
  battery_voltage: number;
  is_charging: boolean;
  has_payload: boolean;
  payload_id: string;
  current_task_id: string;
  task_progress: number;
  nav_state: string;
  localization_ok: boolean;
  connected: boolean;
  software_stopped: boolean;
  error_message: string;
  current_waypoint: string;
  destination_station: string;
  mission_destination?: string;
  mission_destination_xy?: [number, number] | null;
  current_nav_goal_xy?: [number, number] | null;
  route_waypoints: string[];
  mission_leg_id?: string;
  mission_route?: Array<[number, number]>;
  rmf_confirmed_route?: Array<[number, number]>;
  graph_preview_route?: Array<[number, number]>;
  mission_route_seq?: number;
  mission_route_source?: 'rmf_itinerary' | 'rmf_itinerary_plus_graph' | 'graph_preview' | 'none' | string;
  rmf_itinerary?: Array<[number, number]>;
  rmf_itinerary_seq?: number;
  rmf_plan_id?: number;
  rmf_itinerary_version?: number;
  nav2_path?: Array<[number, number]>;
  nav2_path_seq?: number;
  nav2_local_path?: Array<[number, number]>;
  nav2_local_path_seq?: number;
  target_xy?: [number, number] | null;
  is_vacating?: boolean;
  idle_reason?: string;
  idle_reason_detail?: string;
  blocking_resource?: string;
  blocking_robot?: string;
  negotiation_state?: string;
  replan_count?: number;
  last_replan_reason?: string;
  loaded_distance_m?: number;
  empty_distance_m?: number;
  utilization_pct?: number;
  nav2_goals_sent?: number;
  nav2_goals_cancelled?: number;
  unnecessary_stops_count?: number;
  operator_assist_required?: boolean;
  operator_assist_reason?: string;
  docking_state?: string;
  docking_station?: string;
  docking_verified?: boolean;
  docking_x_err_m?: number | null;
  docking_y_err_m?: number | null;
  docking_pos_err_m?: number | null;
  docking_yaw_err_deg?: number | null;
  docking_fail_reason?: string;
  global_planner?: string;
  autonomous_plan_wps?: string[];
  pose_wall_ts?: number;
  distance_traveled_m: number;
  waiting_time_s: number;
}

export interface DockingVerificationRecord {
  sim_time_s: number;
  robot_id: string;
  station_id: string;
  action: string;
  task_id: string;
  x_err_m: number;
  y_err_m: number;
  pos_err_m: number;
  yaw_err_deg: number;
  linear_vel_mps: number;
  angular_vel_rps: number;
  pos_tol_m: number;
  ang_tol_deg: number;
  verified: boolean;
}

export interface TaskInfo {
  task_id: string;
  parcel_id: string;
  pickup_station: string;
  dropoff_station: string;
  priority: number;
  status: string;
  assigned_robot: string;
  progress: number;
  created_time: number;
  started_time: number;
  completed_time: number;
  estimated_duration: number;
  source: string;
  error_message: string;
}

export interface TrafficConflict {
  robot_a: string;
  robot_b: string;
  conflict_type: string;
  location: string;
  resolved_by: string;
}

export interface TrafficSnapshot {
  vertex_locks: Record<string, string>;
  mutex_owners: Record<string, string>;
  blocked_zones: Record<string, string>;
  blocked_edges?: Array<{
    from: string;
    to: string;
    reason: string;
    from_xy: [number, number];
    to_xy: [number, number];
  }>;
  active_conflicts: TrafficConflict[];
  deadlock_count: number;
  collision_count: number;
  obb_collision_count?: number;
  near_miss_count?: number;
  no_progress_count?: number;
  livelock_count?: number;
  min_inter_robot_dist_m?: number | null;
  min_obb_clearance_m?: number | null;
  active_conflict_count: number;
}

export interface RmfMetrics {
  easy_full_control_active: boolean;
  participants_count: number;
  participants: string[];
  itinerary_updates: number;
  negotiations_triggered: number;
  negotiations_concluded: number;
  bids_received: number;
  tasks_dispatched: number;
}

export interface ChargerInfo {
  charger_id?: string;
  x: number;
  y: number;
  reserved_by?: string;
  occupied_by: string;
  status: 'AVAILABLE' | 'RESERVED' | 'OCCUPIED' | 'CHARGING' | 'VACATING' | 'BLOCKED' | string;
  mission_id?: string;
  reservation_time?: number;
  last_update?: number;
  blocked_reason?: string;
}

export interface WaitBayInfo {
  station_id: string;
  x: number;
  y: number;
  reserved_by: string;
  occupied_by: string;
  status: 'AVAILABLE' | 'RESERVED' | 'OCCUPIED' | 'VACATING' | 'BLOCKED' | string;
  mission_id: string;
  reservation_time: number;
  last_update: number;
  blocked_reason: string;
}

export interface ChargingQueueItem {
  position: number;
  robot_id: string;
  battery_pct: number;
  is_manual: boolean;
  waited_s: number;
}

export interface EventLog {
  timestamp: number;
  level: string;
  category: string;
  message: string;
  robot_id?: string;
  task_id?: string;
}

export interface CorridorDefinition {
  corridor_id: string;
  corridor_type: 'WIDE_CORRIDOR' | 'NARROW_CORRIDOR' | 'INTERSECTION' | 'TERMINAL_STATION' | string;
  centerline: Array<[number, number]>;
  polygon: Array<[number, number]>;
  clear_width_m: number;
  permitted_directions: string[];
  speed_limit_mps: number;
  holding_areas: string[];
  entry_exit_boundaries: string[];
  passing_capable: boolean;
  reservation_policy: string;
  mutex_groups: string[];
  blockage_state: string;
  blockage_reason: string;
}

export interface CorridorBlockage {
  from: string;
  to: string;
  state: string;
  reason: string;
  owner_robot: string;
  corridor_id: string;
  ttl_s: number | null;
  created_sim_s: number;
  last_confirmed_sim_s: number;
}

export interface CorridorNetworkSnapshot {
  geometry_spec: {
    robot_width_m: number;
    robot_length_m: number;
    two_way_min_clear_width_m: number;
    one_way_min_clear_width_m: number;
    wide_dual_lane_separation_m: number;
  };
  corridors: CorridorDefinition[];
  blockages: CorridorBlockage[];
  active_blockage_count: number;
}

export interface FleetSnapshot {
  timestamp: number;
  server_wall_ts?: number;
  sim_time_s?: number;
  fleet_name: string;
  profile_name: string;
  warehouse_layout?: string;
  coordination_mode?: string;
  navigation_mode?: string;
  controller_type?: string;
  planner_type?: string;
  rmf_enabled?: boolean;
  fleet_stopped: boolean;
  rmf_adapter_active: boolean;
  rmf_metrics?: RmfMetrics & { active_mutex_locks?: number };
  amr_metrics?: {
    coordination_mode: string;
    navigation_mode?: string;
    controller_type?: string;
    throughput_tasks_per_hr: number;
    total_distance_m: number;
    loaded_distance_m: number;
    empty_distance_m: number;
    deadhead_ratio_pct: number;
    fleet_utilization_pct: number;
    total_waiting_time_s: number;
    total_replans: number;
    blocked_aisle_count: number;
    total_nav2_goals_sent?: number;
    total_nav2_goals_cancelled?: number;
    total_unnecessary_stops?: number;
  };
  corridor_network?: CorridorNetworkSnapshot;
  docking_records?: DockingVerificationRecord[];
  work_stations?: Record<string, WaitBayInfo & { station_type?: string }>;
  ros_bridge_ready: boolean;
  simulation_live: boolean;
  ros_domain_id: number;
  sim_engine: string;
  auto_tasks_enabled: boolean;
  auto_interval_s: number;
  task_seed: number;
  robots: Record<string, RobotTelemetry>;
  tasks: TaskInfo[];
  task_metrics: {
    total_tasks: number;
    completed_tasks: number;
    active_tasks: number;
    paused_tasks?: number;
    pending_tasks: number;
    failed_tasks: number;
    cancelled_tasks: number;
    starvation_count?: number;
    avg_completion_time_s: number;
    per_robot_completed?: Record<string, number>;
    success_rate_pct: number;
  };
  traffic: TrafficSnapshot;
  chargers: Record<string, ChargerInfo>;
  waiting_bays?: Record<string, WaitBayInfo>;
  charging_queue?: ChargingQueueItem[];
  events: EventLog[];
  system_metrics: {
    cpu_pct: number;
    ram_pct: number;
    ram_used_gb: number;
    ram_total_gb: number;
    host_cpu_current_pct?: number | null;
    host_cpu_10s_pct?: number | null;
    host_cpu_peak_pct?: number | null;
    project_cpu_current_pct?: number | null;
    project_cpu_10s_pct?: number | null;
    project_cpu_peak_pct?: number | null;
    be_cpu_current_pct?: number | null;
    ros_cpu_current_pct?: number | null;
    simulation_live?: boolean;
    host_ram_10s_pct?: number | null;
    project_ram_gb?: number | null;
    project_ram_pct?: number | null;
    gpu_util_current_pct?: number | null;
    gpu_util_10s_pct?: number | null;
    gpu_util_peak_pct?: number | null;
    gpu_vram_used_mib?: number | null;
    gpu_vram_total_mib?: number | null;
    gpu_vram_pct?: number | null;
    gazebo_rtf?: number | null;
  };
  throughput_history: Array<{
    timestamp: number;
    completed_tasks: number;
    active_tasks: number;
    active_conflicts: number;
    cpu_pct: number;
    ram_pct: number;
  }>;
}

export interface ResourceHistoryPoint {
  ts: number;
  simulation_live?: boolean;
  host_cpu_pct: number | null;
  project_cpu_pct: number | null;
  be_cpu_pct?: number | null;
  ros_cpu_pct?: number | null;
  host_ram_pct: number | null;
  host_ram_used_gb: number | null;
  host_ram_total_gb: number | null;
  project_ram_gb: number | null;
  project_ram_pct: number | null;
  gpu_util_pct: number | null;
  gpu_vram_used_mib: number | null;
  gpu_vram_total_mib: number | null;
  gpu_vram_pct: number | null;
  gazebo_rtf: number | null;
}

export interface ResourceWindowReport {
  window_min: number;
  summary: FleetSnapshot['system_metrics'];
  stats: {
    window_min: number;
    samples: number;
    host_cpu_avg: number | null;
    host_cpu_peak: number | null;
    project_cpu_avg: number | null;
    project_cpu_peak: number | null;
    host_ram_avg: number | null;
    host_ram_peak: number | null;
    gpu_util_avg: number | null;
    gpu_util_peak: number | null;
  };
  history: ResourceHistoryPoint[];
}

export interface WarehouseLayout {
  warehouse: {
    name: string;
    width: number;
    height: number;
    wall_thickness: number;
  };
  racks: Array<{ id: string; x_min: number; x_max: number; y_min: number; y_max: number }>;
  static_obstacles: Array<{ id: string; x: number; y: number; size_x: number; size_y: number }>;
  dynamic_obstacles?: Array<{ id: string; start_x: number; start_y: number; end_x: number; end_y: number; radius: number }>;
  stations: Array<{ id: string; type: string; x: number; y: number; yaw: number }>;
  waypoints: Array<{ id: string; x: number; y: number; is_intersection?: boolean; is_narrow_aisle?: boolean }>;
  lanes: Array<{ from: string; to: string; bidirectional?: boolean; narrow_aisle?: boolean; mutex_group?: string }>;
}
