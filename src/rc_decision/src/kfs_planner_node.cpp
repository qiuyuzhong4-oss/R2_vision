#include "rc_decision/kfs_planner_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace rc_decision
{
namespace
{

constexpr int CELL_COUNT = 12;
constexpr int R1_MAX = 3;
constexpr int R2_MAX = 4;
constexpr int ACTION_MAX = 48;
constexpr int COST_INF = 0xFFFF;
constexpr int POS_ENTRANCE = -1;
constexpr int POS_EXIT = 12;
constexpr int DIR_N = 0;
constexpr int DIR_E = 1;
constexpr int DIR_S = 2;
constexpr int DIR_W = 3;
constexpr int STATUS_OK = 0;
constexpr int STATUS_BAD_ARG = 1;
constexpr int STATUS_BAD_INPUT = 2;
constexpr int STATUS_NO_PATH = 3;
constexpr int STATUS_OVERFLOW = 4;
constexpr int ACTION_MOVE = 0;
constexpr int ACTION_PICK = 1;
constexpr int ACTION_EXIT = 2;
constexpr int ACTION_TURN = 3;
constexpr int WAYPOINT_STRIDE = 14;
constexpr int STEP_SEQUENCE_STRIDE = 10;
constexpr int PREFER_FAST = 1;
constexpr int PC_STEP_TEMPLATE_NONE = 0;
constexpr int PC_STEP_TEMPLATE_ASCEND_200_HEAD = 1;
constexpr int PC_STEP_TEMPLATE_ASCEND_400_HEAD = 2;
constexpr int PC_STEP_TEMPLATE_DESCEND_200_HEAD = 3;
constexpr int PC_STEP_TEMPLATE_DESCEND_400_HEAD = 4;
constexpr int PC_STEP_DIR_HEAD_FORWARD = 0;
constexpr int VALID_CELL_MASK = 0x0FFF;
constexpr int TOP_ROW_MASK = 0x0007;
constexpr int R1_EDGE_MASK = 0x0F6F;

int bit(int cell) {return 1 << cell;}
int popcount(int mask) {return __builtin_popcount(static_cast<unsigned int>(mask));}

int pos_code(int pos)
{
  if (pos == POS_ENTRANCE) {
    return 0;
  }
  if (pos == POS_EXIT) {
    return 13;
  }
  return pos + 1;
}

int code_pos(int code)
{
  if (code == 0) {
    return POS_ENTRANCE;
  }
  if (code == 13) {
    return POS_EXIT;
  }
  return code - 1;
}

int state_index(int pc, int d, int taken, int taken_states)
{
  return ((pc * 4 + d) * taken_states) + taken;
}

void state_decode(int index, int taken_states, int & pc, int & d, int & taken)
{
  taken = index % taken_states;
  int tmp = index / taken_states;
  d = tmp % 4;
  pc = tmp / 4;
}

std::vector<int> adjacent(int pos)
{
  if (pos == POS_ENTRANCE) {
    return {0, 1, 2};
  }
  if (pos == POS_EXIT || pos < 0 || pos >= CELL_COUNT) {
    return {};
  }
  const int row = pos / 3;
  const int col = pos % 3;
  std::vector<int> result;
  if (row > 0) {
    result.push_back(pos - 3);
  }
  if (row < 3) {
    result.push_back(pos + 3);
  }
  if (col > 0) {
    result.push_back(pos - 1);
  }
  if (col < 2) {
    result.push_back(pos + 1);
  }
  return result;
}

int direction_between(int src, int dst)
{
  if (src == POS_ENTRANCE) {
    return DIR_S;
  }
  const int r1 = src / 3;
  const int c1 = src % 3;
  const int r2 = dst / 3;
  const int c2 = dst % 3;
  if (r2 < r1) {
    return DIR_N;
  }
  if (r2 > r1) {
    return DIR_S;
  }
  if (c2 > c1) {
    return DIR_E;
  }
  return DIR_W;
}

int turn_cost(int cur, int tgt, const KfsConfig & cfg)
{
  int delta = std::abs(cur - tgt);
  if (delta > 2) {
    delta = 4 - delta;
  }
  if (delta == 0) {
    return 0;
  }
  if (delta == 1) {
    return cfg.turn90_cost;
  }
  return cfg.turn180_cost;
}

int height_at(int pos, const KfsConfig & cfg)
{
  if (pos == POS_ENTRANCE || pos == POS_EXIT) {
    return cfg.outside_height;
  }
  return cfg.heights.at(static_cast<size_t>(pos));
}

double height_cm_at(int pos, const KfsConfig & cfg)
{
  if (pos == POS_ENTRANCE || pos == POS_EXIT) {
    return static_cast<double>(cfg.outside_height) * 20.0;
  }
  return cfg.step_heights_cm.at(static_cast<size_t>(pos));
}

int terrain_cost(int src, int dst, const KfsConfig & cfg)
{
  const int delta = height_at(dst, cfg) - height_at(src, cfg);
  if (delta > 0) {
    return cfg.move_cost + delta * cfg.up_cost;
  }
  if (delta < 0) {
    return cfg.move_cost + (-delta) * cfg.down_cost;
  }
  return cfg.move_cost;
}

KfsWaypoint waypoint_from_values(
  const std::vector<double> & values, size_t base, size_t stride, const KfsConfig & cfg)
{
  KfsWaypoint wp;
  wp.x = values.at(base);
  wp.y = values.at(base + 1);
  wp.yaw = values.at(base + 2);
  wp.wait = cfg.default_wait;
  wp.speed = cfg.default_speed;
  wp.tolerance = cfg.default_tolerance;
  wp.pole_mode = cfg.default_pole_mode;
  wp.pole_lift = cfg.default_pole_lift;
  wp.yaw_tolerance = cfg.default_yaw_tolerance;
  if (stride == 6) {
    wp.tolerance = values.at(base + 3);
    wp.pole_mode = static_cast<int>(std::lround(values.at(base + 4)));
    wp.yaw_tolerance = values.at(base + 5);
  } else if (stride == 9 || stride == 10) {
    wp.wait = values.at(base + 3);
    wp.speed = values.at(base + 4);
    wp.tolerance = values.at(base + 5);
    wp.pole_mode = static_cast<int>(std::lround(values.at(base + 6)));
    wp.pole_lift = {values.at(base + 7), values.at(base + 8)};
    if (stride == 10) {
      wp.yaw_tolerance = values.at(base + 9);
    }
  }
  return wp;
}

std::vector<KfsWaypoint> parse_waypoint_table(
  const std::vector<double> & values, size_t count, const std::string & name, const KfsConfig & cfg)
{
  size_t stride = 0;
  if (values.size() == count * 3) {
    stride = 3;
  } else if (values.size() == count * 6) {
    stride = 6;
  } else if (values.size() == count * 9) {
    stride = 9;
  } else if (values.size() == count * 10) {
    stride = 10;
  } else {
    throw std::runtime_error(
      name + " must contain " + std::to_string(count * 3) + ", " +
      std::to_string(count * 6) + ", " + std::to_string(count * 9) + ", or " +
      std::to_string(count * 10) + " numbers");
  }
  std::vector<KfsWaypoint> waypoints;
  for (size_t i = 0; i < count; ++i) {
    waypoints.push_back(waypoint_from_values(values, i * stride, stride, cfg));
  }
  return waypoints;
}

std::vector<std::vector<double>> parse_side_radar_yaw_table(
  const std::vector<double> & values, size_t count, const std::string & name)
{
  if (values.size() != count * 2) {
    throw std::runtime_error(name + " must contain " + std::to_string(count * 2) + " numbers");
  }
  std::vector<std::vector<double>> table;
  for (size_t i = 0; i < count; ++i) {
    table.push_back({values[i * 2], values[i * 2 + 1]});
  }
  return table;
}

const KfsWaypoint & waypoint_for_pos(int pos, int previous, const KfsConfig & cfg, int target = -99)
{
  if (0 <= pos && pos < CELL_COUNT) {
    return cfg.cell_wp.at(static_cast<size_t>(pos));
  }
  if (pos == POS_ENTRANCE) {
    int idx = target >= 0 && target <= 2 ? target : previous;
    if (idx < 0 || idx > 2) {
      idx = 1;
    }
    return cfg.entrance_wp.at(static_cast<size_t>(idx));
  }
  if (pos == POS_EXIT) {
    int idx = previous >= 9 && previous <= 11 ? previous - 9 : 1;
    return cfg.exit_wp.at(static_cast<size_t>(idx));
  }
  throw std::runtime_error("unsupported waypoint position: " + std::to_string(pos));
}

double pick_yaw_for_transition(int src, int dst, int straight_dir, int previous, const KfsConfig & cfg)
{
  const auto & wp = waypoint_for_pos(src, previous, cfg, dst);
  if (!(0 <= src && src < CELL_COUNT && 0 <= dst && dst < CELL_COUNT)) {
    return wp.yaw;
  }
  const int pick_dir = direction_between(src, dst);
  const int delta = (pick_dir - straight_dir + 4) % 4;
  if (delta == 3) {
    return cfg.cell_side_radar_yaws.at(static_cast<size_t>(src)).at(0);
  }
  if (delta == 1) {
    return cfg.cell_side_radar_yaws.at(static_cast<size_t>(src)).at(1);
  }
  return wp.yaw;
}

double straight_yaw_for_transition(int src, int dst, int previous, const KfsConfig & cfg)
{
  if (dst == POS_EXIT) {
    return waypoint_for_pos(src, previous, cfg).yaw;
  }
  if (src == POS_ENTRANCE) {
    return waypoint_for_pos(src, previous, cfg, dst).yaw;
  }
  if (0 <= src && src < CELL_COUNT && 0 <= dst && dst < CELL_COUNT) {
    return waypoint_for_pos(src, previous, cfg, dst).yaw;
  }
  throw std::runtime_error("unsupported straight yaw transition");
}

double step_height_cm(int pos, const KfsConfig & cfg)
{
  if (0 <= pos && pos < CELL_COUNT) {
    return cfg.step_heights_cm.at(static_cast<size_t>(pos));
  }
  return 0.0;
}

int step_template_for_transition(int src, int dst, const KfsConfig & cfg)
{
  const double delta_cm = height_cm_at(dst, cfg) - height_cm_at(src, cfg);
  const double abs_delta_cm = std::abs(delta_cm);
  if (abs_delta_cm < 1e-3) {
    return PC_STEP_TEMPLATE_NONE;
  }
  if (delta_cm > 0.0) {
    if (abs_delta_cm <= 25.0) {
      return PC_STEP_TEMPLATE_ASCEND_200_HEAD;
    }
    if (abs_delta_cm <= 45.0) {
      return PC_STEP_TEMPLATE_ASCEND_400_HEAD;
    }
    return PC_STEP_TEMPLATE_NONE;
  }
  if (abs_delta_cm <= 25.0) {
    return PC_STEP_TEMPLATE_DESCEND_200_HEAD;
  }
  if (abs_delta_cm <= 45.0) {
    return PC_STEP_TEMPLATE_DESCEND_400_HEAD;
  }
  return PC_STEP_TEMPLATE_NONE;
}

void append_waypoint_record(
  std::vector<float> & out, int kind, int src, int dst, double x, double y, double yaw,
  double step_height, const KfsConfig & cfg, const KfsWaypoint * wp)
{
  const double wait = wp ? wp->wait : cfg.default_wait;
  const double speed = wp ? wp->speed : cfg.default_speed;
  const double tolerance = wp ? wp->tolerance : cfg.default_tolerance;
  const int pole_mode = wp ? wp->pole_mode : cfg.default_pole_mode;
  const auto & pole_lift = wp ? wp->pole_lift : cfg.default_pole_lift;
  const double yaw_tolerance = wp ? wp->yaw_tolerance : cfg.default_yaw_tolerance;
  const float values[] = {
    static_cast<float>(kind),
    static_cast<float>(src),
    static_cast<float>(dst),
    static_cast<float>(x),
    static_cast<float>(y),
    static_cast<float>(yaw),
    static_cast<float>(step_height),
    static_cast<float>(wait),
    static_cast<float>(speed),
    static_cast<float>(tolerance),
    static_cast<float>(pole_mode),
    static_cast<float>(pole_lift.at(0)),
    static_cast<float>(pole_lift.at(1)),
    static_cast<float>(yaw_tolerance),
  };
  out.insert(out.end(), std::begin(values), std::end(values));
}

bool cell_near_mask(int cell, int mask)
{
  for (const auto nb : adjacent(cell)) {
    if (mask & bit(nb)) {
      return true;
    }
  }
  return false;
}

int risk_cost(int cell, int fake_mask, int r1_block_mask, const KfsConfig & cfg)
{
  int cost = 0;
  if (cfg.near_fake_cost && cell_near_mask(cell, fake_mask)) {
    cost += cfg.near_fake_cost;
  }
  if (cfg.near_r1_cost && cell_near_mask(cell, r1_block_mask)) {
    cost += cfg.near_r1_cost;
  }
  return cost;
}

int taken_original_mask(int taken, const std::vector<int> & r2_cells)
{
  int mask = 0;
  for (size_t i = 0; i < r2_cells.size(); ++i) {
    if (taken & (1 << i)) {
      mask |= bit(r2_cells[i]);
    }
  }
  return mask;
}

int r2_index(int cell, const std::vector<int> & r2_cells)
{
  const auto iter = std::find(r2_cells.begin(), r2_cells.end(), cell);
  if (iter == r2_cells.end()) {
    return -1;
  }
  return static_cast<int>(std::distance(r2_cells.begin(), iter));
}

bool is_walkable(int cell, int r1_block_mask, int r2_mask, int fake_mask, int taken_original)
{
  const int cb = bit(cell);
  if (fake_mask & cb) {
    return false;
  }
  if (r1_block_mask & cb) {
    return false;
  }
  if ((r2_mask & cb) && !(taken_original & cb)) {
    return false;
  }
  return true;
}

int validate_request(const KfsRequest & req)
{
  if ((req.r1_mask & ~VALID_CELL_MASK) || (req.r2_mask & ~VALID_CELL_MASK) ||
    (req.fake_mask & ~VALID_CELL_MASK))
  {
    return STATUS_BAD_INPUT;
  }
  if ((req.r1_mask & req.r2_mask) || (req.r1_mask & req.fake_mask) ||
    (req.r2_mask & req.fake_mask))
  {
    return STATUS_BAD_INPUT;
  }
  if (popcount(req.fake_mask) != 1) {
    return STATUS_BAD_INPUT;
  }
  if (req.fake_mask & TOP_ROW_MASK) {
    return STATUS_BAD_INPUT;
  }
  if (popcount(req.r1_mask) > R1_MAX) {
    return STATUS_BAD_INPUT;
  }
  if (popcount(req.r2_mask) == 0 || popcount(req.r2_mask) > R2_MAX) {
    return STATUS_BAD_INPUT;
  }
  if (req.r1_mask & ~R1_EDGE_MASK) {
    return STATUS_BAD_INPUT;
  }
  if (req.start_dir < DIR_N || req.start_dir > DIR_W) {
    return STATUS_BAD_INPUT;
  }
  return STATUS_OK;
}

int search_one_clear_mask(
  const KfsRequest & req, const KfsConfig & cfg, int clear_mask, int target_count,
  const std::vector<int> & r2_cells, int top_r2_taken_mask, KfsResult & result)
{
  const int r2_count = static_cast<int>(r2_cells.size());
  const int taken_states = 1 << r2_count;
  const int r1_block_mask = req.r1_mask & ~clear_mask;
  const int start_pc = pos_code(POS_ENTRANCE);
  const int start_dir = req.start_dir;
  const int start_idx = state_index(start_pc, start_dir, 0, taken_states);

  std::unordered_map<int, int> dist;
  std::unordered_map<int, int> prev;
  std::unordered_map<int, KfsAction> action;
  using QueueItem = std::pair<int, int>;
  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> heap;
  dist[start_idx] = 0;
  heap.emplace(0, start_idx);

  int best_cost = COST_INF;
  std::optional<int> best_terminal;

  while (!heap.empty()) {
    const auto [cur_cost, current] = heap.top();
    heap.pop();
    if (dist[current] < cur_cost) {
      continue;
    }
    int pc = 0;
    int dir = 0;
    int taken = 0;
    state_decode(current, taken_states, pc, dir, taken);
    const int pos = code_pos(pc);
    if (pos == POS_EXIT) {
      continue;
    }
    const int collected = popcount(taken);

    if (pos >= 9 && pos <= 11 && collected >= 1 && collected >= target_count) {
      const int exit_idx = pos - 9;
      const int step_cost = cfg.exit_cost + turn_cost(dir, DIR_S, cfg) + cfg.exit_bias.at(exit_idx);
      const int next_cost = cur_cost + step_cost;
      const int next_idx = state_index(pos_code(POS_EXIT), DIR_S, taken, taken_states);
      if (!dist.count(next_idx) || next_cost < dist[next_idx]) {
        dist[next_idx] = next_cost;
        prev[next_idx] = current;
        action[next_idx] = {ACTION_EXIT, pos, POS_EXIT, step_cost};
        heap.emplace(next_cost, next_idx);
        if (next_cost < best_cost) {
          best_cost = next_cost;
          best_terminal = next_idx;
        }
      }
    }

    const auto near = adjacent(pos);
    for (const auto nb : near) {
      const int ri = r2_index(nb, r2_cells);
      if (ri < 0) {
        continue;
      }
      const int nb_bit = 1 << ri;
      if (taken & nb_bit) {
        continue;
      }
      if (top_r2_taken_mask && taken == 0) {
        if (pos != POS_ENTRANCE || !(top_r2_taken_mask & nb_bit)) {
          continue;
        }
      }
      const int next_taken = taken | nb_bit;
      const int pick_dir = direction_between(pos, nb);
      const int step_cost = turn_cost(dir, pick_dir, cfg) + cfg.pickup_cost;
      const int next_idx = state_index(pc, pick_dir, next_taken, taken_states);
      const int next_cost = cur_cost + step_cost;
      if (!dist.count(next_idx) || next_cost < dist[next_idx]) {
        dist[next_idx] = next_cost;
        prev[next_idx] = current;
        action[next_idx] = {ACTION_PICK, pos, nb, step_cost};
        heap.emplace(next_cost, next_idx);
      }
    }

    if (pos == POS_ENTRANCE && top_r2_taken_mask && taken == 0) {
      continue;
    }

    const int taken_orig = taken_original_mask(taken, r2_cells);
    for (const auto dest : near) {
      if (!is_walkable(dest, r1_block_mask, req.r2_mask, req.fake_mask, taken_orig)) {
        continue;
      }
      const int move_dir = direction_between(pos, dest);
      const int step_cost =
        turn_cost(dir, move_dir, cfg) + terrain_cost(pos, dest, cfg) +
        risk_cost(dest, req.fake_mask, r1_block_mask, cfg);
      const int next_idx = state_index(pos_code(dest), move_dir, taken, taken_states);
      const int next_cost = cur_cost + step_cost;
      if (!dist.count(next_idx) || next_cost < dist[next_idx]) {
        dist[next_idx] = next_cost;
        prev[next_idx] = current;
        action[next_idx] = {ACTION_MOVE, pos, dest, step_cost};
        heap.emplace(next_cost, next_idx);
      }
    }
  }

  if (!best_terminal) {
    return STATUS_NO_PATH;
  }

  std::vector<KfsAction> actions;
  int cursor = *best_terminal;
  while (cursor != start_idx) {
    if (actions.size() >= ACTION_MAX) {
      return STATUS_OVERFLOW;
    }
    if (!prev.count(cursor)) {
      return STATUS_NO_PATH;
    }
    actions.push_back(action[cursor]);
    cursor = prev[cursor];
  }
  std::reverse(actions.begin(), actions.end());

  int pc = 0;
  int dir = 0;
  int taken_final = 0;
  state_decode(*best_terminal, taken_states, pc, dir, taken_final);
  result.clear_mask = clear_mask;
  result.taken_mask = taken_original_mask(taken_final, r2_cells);
  result.r2_cost = best_cost;
  result.collected_count = popcount(taken_final);
  result.actions = actions;
  return STATUS_OK;
}

std::vector<double> get_double_array(rclcpp::Node & node, const std::string & name)
{
  const auto param = node.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    return param.as_double_array();
  }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    const auto ints = param.as_integer_array();
    return std::vector<double>(ints.begin(), ints.end());
  }
  return {};
}

std::vector<int> get_int_array(rclcpp::Node & node, const std::string & name)
{
  const auto param = node.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    const auto values = param.as_integer_array();
    return std::vector<int>(values.begin(), values.end());
  }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    const auto values = param.as_double_array();
    std::vector<int> out;
    for (const auto value : values) {
      out.push_back(static_cast<int>(std::lround(value)));
    }
    return out;
  }
  return {};
}

const char * kind_name(int kind)
{
  switch (kind) {
    case ACTION_MOVE:
      return "MOVE";
    case ACTION_PICK:
      return "PICK";
    case ACTION_EXIT:
      return "EXIT";
    case ACTION_TURN:
      return "TURN";
    default:
      return "UNKNOWN";
  }
}

}  // namespace

int kfs_plan(const KfsRequest & req, const KfsConfig & cfg, KfsResult & result)
{
  const int status = validate_request(req);
  if (status != STATUS_OK) {
    return status;
  }

  std::vector<int> r2_cells;
  int top_r2_taken_mask = 0;
  for (int cell = 0; cell < CELL_COUNT; ++cell) {
    if (req.r2_mask & bit(cell)) {
      if (r2_cells.size() >= R2_MAX) {
        return STATUS_BAD_INPUT;
      }
      if (bit(cell) & TOP_ROW_MASK) {
        top_r2_taken_mask |= (1 << static_cast<int>(r2_cells.size()));
      }
      r2_cells.push_back(cell);
    }
  }

  int target_count = req.target_count;
  if (target_count == 0 || target_count > static_cast<int>(r2_cells.size())) {
    target_count = static_cast<int>(r2_cells.size());
  }

  bool found = false;
  KfsResult best_result;
  std::vector<int> clear_masks;
  if (cfg.allow_r1_clear) {
    int clear_mask = req.r1_mask;
    while (true) {
      clear_masks.push_back(clear_mask);
      if (clear_mask == 0) {
        break;
      }
      clear_mask = (clear_mask - 1) & req.r1_mask;
    }
  } else {
    clear_masks.push_back(0);
  }

  for (const auto clear_mask : clear_masks) {
    KfsResult temp;
    const int st = search_one_clear_mask(
      req, cfg, clear_mask, target_count, r2_cells, top_r2_taken_mask, temp);
    if (st == STATUS_OK) {
      if (!found) {
        best_result = temp;
        found = true;
      } else {
        const int rc = popcount(best_result.clear_mask);
        const int tc = popcount(temp.clear_mask);
        const int rs = best_result.r2_cost + rc * cfg.r1_clear_cost;
        const int ts = temp.r2_cost + tc * cfg.r1_clear_cost;
        bool better = false;
        if (req.prefer == PREFER_FAST) {
          better = ts < rs ||
            (ts == rs && tc < rc) ||
            (ts == rs && tc == rc && temp.r2_cost < best_result.r2_cost);
        } else {
          better = tc < rc || (tc == rc && temp.r2_cost < best_result.r2_cost);
        }
        if (better) {
          best_result = temp;
        }
      }
    } else if (st == STATUS_OVERFLOW) {
      return STATUS_OVERFLOW;
    }
  }

  if (!found) {
    return STATUS_NO_PATH;
  }
  result = best_result;
  return STATUS_OK;
}

std::vector<float> action_waypoints(const std::vector<KfsAction> & actions, const KfsConfig & cfg)
{
  std::vector<float> records;
  int previous = POS_ENTRANCE;
  for (const auto & action : actions) {
    if (action.kind == ACTION_MOVE) {
      const auto & src_wp = waypoint_for_pos(action.src, previous, cfg, action.dst);
      const double turn_yaw = straight_yaw_for_transition(action.src, action.dst, previous, cfg);
      append_waypoint_record(
        records, ACTION_TURN, action.src, action.dst, src_wp.x, src_wp.y, turn_yaw,
        step_height_cm(action.src, cfg), cfg, &src_wp);
      const auto & wp = waypoint_for_pos(action.dst, action.src, cfg);
      append_waypoint_record(
        records, action.kind, action.src, action.dst, wp.x, wp.y, wp.yaw,
        step_height_cm(action.dst, cfg), cfg, &wp);
      previous = action.dst;
    } else if (action.kind == ACTION_PICK) {
      const auto & wp = waypoint_for_pos(action.src, previous, cfg, action.dst);
      const double yaw =
        pick_yaw_for_transition(action.src, action.dst, cfg.straight_dir, previous, cfg);
      append_waypoint_record(
        records, ACTION_TURN, action.src, action.dst, wp.x, wp.y, yaw,
        step_height_cm(action.src, cfg), cfg, &wp);
      append_waypoint_record(
        records, action.kind, action.src, action.dst, wp.x, wp.y, yaw,
        step_height_cm(action.src, cfg), cfg, &wp);
      previous = action.src;
    } else if (action.kind == ACTION_EXIT) {
      const auto & src_wp = waypoint_for_pos(action.src, previous, cfg);
      const double turn_yaw = straight_yaw_for_transition(action.src, action.dst, previous, cfg);
      append_waypoint_record(
        records, ACTION_TURN, action.src, action.dst, src_wp.x, src_wp.y, turn_yaw,
        step_height_cm(action.src, cfg), cfg, &src_wp);
      const auto & wp = waypoint_for_pos(action.dst, action.src, cfg);
      append_waypoint_record(
        records, action.kind, action.src, action.dst, wp.x, wp.y, wp.yaw,
        step_height_cm(action.dst, cfg), cfg, &wp);
      previous = action.dst;
    }
  }
  return records;
}

std::vector<float> action_step_records(const std::vector<KfsAction> & actions, const KfsConfig & cfg)
{
  std::vector<float> records;
  int previous = POS_ENTRANCE;
  for (const auto & action : actions) {
    if (action.kind == ACTION_MOVE || action.kind == ACTION_EXIT) {
      const int template_id = step_template_for_transition(action.src, action.dst, cfg);
      if (template_id != PC_STEP_TEMPLATE_NONE) {
        const auto & trigger_wp = waypoint_for_pos(action.src, previous, cfg, action.dst);
        const double yaw = straight_yaw_for_transition(action.src, action.dst, previous, cfg);
        const float values[] = {
          static_cast<float>(action.kind),
          static_cast<float>(action.src),
          static_cast<float>(action.dst),
          static_cast<float>(trigger_wp.x),
          static_cast<float>(trigger_wp.y),
          static_cast<float>(yaw),
          static_cast<float>(template_id),
          static_cast<float>(cfg.default_travel_dir),
          static_cast<float>(yaw),
          static_cast<float>(cfg.step_yaw_tolerance_rad),
        };
        records.insert(records.end(), std::begin(values), std::end(values));
      }
    }
    if (action.kind == ACTION_MOVE) {
      previous = action.dst;
    } else if (action.kind == ACTION_PICK) {
      previous = action.src;
    } else if (action.kind == ACTION_EXIT) {
      previous = action.dst;
    }
  }
  return records;
}

KFSPlannerNode::KFSPlannerNode()
: Node("kfs_planner")
{
  const std::vector<std::string> required = {
    "move_cost", "up_cost", "down_cost", "turn90_cost", "turn180_cost", "pickup_cost",
    "exit_cost", "r1_clear_cost", "allow_r1_clear", "near_fake_cost", "near_r1_cost",
    "exit_bias", "heights", "step_heights_cm", "outside_height", "start_dir",
    "straight_dir", "step_yaw_tolerance_rad", "default_travel_dir", "default_wait",
    "default_speed", "default_tolerance", "default_pole_mode", "default_pole_lift",
    "default_yaw_tolerance", "cell_waypoints", "entrance_waypoints", "exit_waypoints",
    "cell_side_radar_yaws"};
  for (const auto & name : required) {
    declare_parameter(name, rclcpp::PARAMETER_NOT_SET);
  }
  declare_parameter<std::string>("input_topic", "/operator/kfs_info");
  declare_parameter<std::string>("action_sequence_topic", "/r2/action_sequence");
  declare_parameter<std::string>("waypoint_sequence_topic", "/r2/waypoint_sequence");
  declare_parameter<std::string>("step_sequence_topic", "/r2/step_sequence");
  declare_parameter<std::string>("plan_status_topic", "/r2/plan_status");

  load_params();

  const auto input_topic = get_parameter("input_topic").as_string();
  const auto action_sequence_topic = get_parameter("action_sequence_topic").as_string();
  const auto waypoint_sequence_topic = get_parameter("waypoint_sequence_topic").as_string();
  const auto step_sequence_topic = get_parameter("step_sequence_topic").as_string();
  const auto plan_status_topic = get_parameter("plan_status_topic").as_string();

  sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
    input_topic, 10, std::bind(&KFSPlannerNode::on_kfs_info, this, std::placeholders::_1));
  pub_actions_ = create_publisher<std_msgs::msg::Int32MultiArray>(action_sequence_topic, 10);
  pub_waypoints_ =
    create_publisher<std_msgs::msg::Float32MultiArray>(waypoint_sequence_topic, 10);
  pub_steps_ = create_publisher<std_msgs::msg::Float32MultiArray>(step_sequence_topic, 10);
  pub_status_ = create_publisher<std_msgs::msg::Int32>(plan_status_topic, 10);

  RCLCPP_INFO(get_logger(), "KFS规划节点已启动");
  RCLCPP_INFO(
    get_logger(),
    "等待 %s 消息...\n格式: [r2_mask, fake_mask, r1_mask, target_count, prefer, start_dir]",
    input_topic.c_str());
}

void KFSPlannerNode::load_params()
{
  cfg_.move_cost = get_parameter("move_cost").as_int();
  cfg_.up_cost = get_parameter("up_cost").as_int();
  cfg_.down_cost = get_parameter("down_cost").as_int();
  cfg_.turn90_cost = get_parameter("turn90_cost").as_int();
  cfg_.turn180_cost = get_parameter("turn180_cost").as_int();
  cfg_.pickup_cost = get_parameter("pickup_cost").as_int();
  cfg_.exit_cost = get_parameter("exit_cost").as_int();
  cfg_.r1_clear_cost = get_parameter("r1_clear_cost").as_int();
  cfg_.allow_r1_clear = get_parameter("allow_r1_clear").as_bool();
  cfg_.near_fake_cost = get_parameter("near_fake_cost").as_int();
  cfg_.near_r1_cost = get_parameter("near_r1_cost").as_int();
  cfg_.exit_bias = get_int_array(*this, "exit_bias");
  cfg_.heights = get_int_array(*this, "heights");
  cfg_.step_heights_cm = get_double_array(*this, "step_heights_cm");
  cfg_.outside_height = get_parameter("outside_height").as_int();
  cfg_.start_dir = get_parameter("start_dir").as_int();
  cfg_.straight_dir = get_parameter("straight_dir").as_int();
  cfg_.step_yaw_tolerance_rad = get_parameter("step_yaw_tolerance_rad").as_double();
  cfg_.default_travel_dir = get_parameter("default_travel_dir").as_int();
  cfg_.default_wait = get_parameter("default_wait").as_double();
  cfg_.default_speed = get_parameter("default_speed").as_double();
  cfg_.default_tolerance = get_parameter("default_tolerance").as_double();
  cfg_.default_pole_mode = get_parameter("default_pole_mode").as_int();
  cfg_.default_pole_lift = get_double_array(*this, "default_pole_lift");
  cfg_.default_yaw_tolerance = get_parameter("default_yaw_tolerance").as_double();

  cfg_.cell_wp = parse_waypoint_table(get_double_array(*this, "cell_waypoints"), CELL_COUNT, "cell_waypoints", cfg_);
  cfg_.entrance_wp = parse_waypoint_table(get_double_array(*this, "entrance_waypoints"), 3, "entrance_waypoints", cfg_);
  cfg_.exit_wp = parse_waypoint_table(get_double_array(*this, "exit_waypoints"), 3, "exit_waypoints", cfg_);
  cfg_.cell_side_radar_yaws =
    parse_side_radar_yaw_table(get_double_array(*this, "cell_side_radar_yaws"), CELL_COUNT, "cell_side_radar_yaws");

  if (cfg_.heights.size() != CELL_COUNT || cfg_.step_heights_cm.size() != CELL_COUNT) {
    throw std::runtime_error("heights and step_heights_cm must contain 12 values");
  }
  if (cfg_.start_dir < DIR_N || cfg_.start_dir > DIR_W || cfg_.straight_dir < DIR_N ||
    cfg_.straight_dir > DIR_W)
  {
    throw std::runtime_error("start_dir and straight_dir must be 0=N, 1=E, 2=S, or 3=W");
  }
  if (cfg_.default_travel_dir != PC_STEP_DIR_HEAD_FORWARD) {
    throw std::runtime_error("only head-forward step travel_dir is supported now");
  }
  if (cfg_.default_wait < 0.0 || cfg_.default_speed <= 0.0 || cfg_.default_tolerance <= 0.0 ||
    cfg_.default_yaw_tolerance <= 0.0)
  {
    throw std::runtime_error("invalid default KFS execution parameters");
  }
  if (cfg_.default_pole_lift.size() != 2) {
    throw std::runtime_error("default_pole_lift must contain [front, back]");
  }
}

void KFSPlannerNode::on_kfs_info(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
{
  const auto & data = msg->data;
  if (data.size() < 3) {
    RCLCPP_ERROR(get_logger(), "消息格式错误，至少需要3个元素");
    publish_status(STATUS_BAD_ARG);
    return;
  }

  KfsRequest req;
  req.r2_mask = data[0];
  req.fake_mask = data[1];
  req.r1_mask = data[2];
  req.target_count = data.size() > 3 ? data[3] : 0;
  req.prefer = data.size() > 4 ? data[4] : PREFER_FAST;
  req.start_dir = data.size() > 5 ? data[5] : cfg_.start_dir;

  RCLCPP_INFO(
    get_logger(), "收到规划请求: r2=0x%X, fake=0x%X, r1=0x%X, target=%d, start_dir=%d",
    req.r2_mask, req.fake_mask, req.r1_mask, req.target_count, req.start_dir);

  KfsResult result;
  const int status = kfs_plan(req, cfg_, result);
  publish_status(status);
  if (status != STATUS_OK) {
    RCLCPP_WARN(get_logger(), "规划失败，状态码: %d", status);
    return;
  }

  std_msgs::msg::Int32MultiArray actions_out;
  for (const auto & action : result.actions) {
    actions_out.data.push_back(action.kind);
    actions_out.data.push_back(action.src);
    actions_out.data.push_back(action.dst);
  }
  pub_actions_->publish(actions_out);

  std_msgs::msg::Float32MultiArray wp_out;
  wp_out.data = action_waypoints(result.actions, cfg_);
  pub_waypoints_->publish(wp_out);

  std_msgs::msg::Float32MultiArray step_out;
  step_out.data = action_step_records(result.actions, cfg_);
  pub_steps_->publish(step_out);

  log_result(result, wp_out.data, step_out.data);
}

void KFSPlannerNode::publish_status(int status)
{
  std_msgs::msg::Int32 msg;
  msg.data = status;
  pub_status_->publish(msg);
}

void KFSPlannerNode::log_result(
  const KfsResult & result, const std::vector<float> & waypoint_data,
  const std::vector<float> & step_data)
{
  std::ostringstream lines;
  lines << "规划成功: 收集" << result.collected_count << "个KFS, 总代价=" << result.r2_cost
        << ", 清除R1=0x" << std::hex << result.clear_mask << std::dec << "\n动作序列:";
  for (size_t i = 0; i < result.actions.size(); ++i) {
    const auto & action = result.actions[i];
    lines << "\n  [" << i + 1 << "] " << kind_name(action.kind) << "  "
          << action.src << " -> " << action.dst << "  (代价=" << action.cost << ")";
  }
  if (!waypoint_data.empty()) {
    lines << "\n航点序列:";
    for (size_t i = 0; i + WAYPOINT_STRIDE <= waypoint_data.size(); i += WAYPOINT_STRIDE) {
      lines << "\n  [" << i / WAYPOINT_STRIDE + 1 << "] "
            << kind_name(static_cast<int>(waypoint_data[i])) << " "
            << static_cast<int>(waypoint_data[i + 1]) << "->"
            << static_cast<int>(waypoint_data[i + 2]) << " x=" << waypoint_data[i + 3]
            << ", y=" << waypoint_data[i + 4] << ", yaw=" << waypoint_data[i + 5]
            << ", step=" << waypoint_data[i + 6] << "cm";
    }
  }
  if (!step_data.empty()) {
    lines << "\n台阶触发序列:";
    for (size_t i = 0; i + STEP_SEQUENCE_STRIDE <= step_data.size(); i += STEP_SEQUENCE_STRIDE) {
      lines << "\n  [" << i / STEP_SEQUENCE_STRIDE + 1 << "] "
            << kind_name(static_cast<int>(step_data[i])) << " "
            << static_cast<int>(step_data[i + 1]) << "->"
            << static_cast<int>(step_data[i + 2]) << " template="
            << static_cast<int>(step_data[i + 6]);
    }
  }
  RCLCPP_INFO(get_logger(), "%s", lines.str().c_str());
}

}  // namespace rc_decision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_decision::KFSPlannerNode>());
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
