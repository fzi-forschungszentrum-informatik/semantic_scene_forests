// Copyright (c) 2026 FZI Forschungszentrum Informatik
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <chrono>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include "semantic_scene_forests_manager/worker_interface.hpp"

namespace semantic_scene_forests_manager {

//! Deletes edgeless concepts every `<name>.interval_seconds`.
class PruningWorker : public IWorker
{
public:
  void initialize(rclcpp::Node& node,
                  std::shared_ptr<fzi::semantic_scene_forests::SceneGraph> graph,
                  const std::string& name,
                  diagnostic_updater::Updater& diagnostics) override
  {
    m_graph  = std::move(graph);
    m_logger = node.get_logger().get_child(name);
    m_interval =
      std::chrono::duration<double>(node.declare_parameter(name + ".interval_seconds", 10.0));
    if (m_interval.count() <= 0.0)
    {
      throw std::invalid_argument(name + ".interval_seconds must be positive");
    }
    diagnostics.add(name + " health", this, &PruningWorker::onDiagnostic);
  }

  void start() override
  {
    m_thread = std::jthread([this](const std::stop_token& stop) { run(stop); });
  }

  void stop() override
  {
    m_thread.request_stop();
    if (m_thread.joinable())
    {
      m_thread.join();
    }
  }

private:
  void run(const std::stop_token& stop)
  {
    std::mutex mutex;
    std::condition_variable_any wake;
    std::unique_lock lock{mutex};
    while (true)
    {
      wake.wait_for(lock, stop, m_interval, [] { return false; });
      if (stop.stop_requested())
      {
        return;
      }
      try
      {
        const auto PRUNED = static_cast<int>(m_graph->pruneIsolatedConcepts().size());
        RCLCPP_DEBUG(m_logger, "Pruned %d isolated concepts", PRUNED);
        const std::scoped_lock STATS_LOCK{m_stats_mutex};
        m_pruned += PRUNED;
        m_last_error.clear();
      }
      catch (const std::exception& e)
      {
        RCLCPP_ERROR(m_logger, "Pruning failed: %s", e.what());
        const std::scoped_lock STATS_LOCK{m_stats_mutex};
        m_last_error = e.what();
      }
    }
  }

  void onDiagnostic(diagnostic_updater::DiagnosticStatusWrapper& stat)
  {
    const std::scoped_lock LOCK{m_stats_mutex};
    stat.add("Pruned concepts", m_pruned);
    if (!m_last_error.empty())
    {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN,
                   "Last pruning failed: " + m_last_error);
      return;
    }
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK,
                 "Pruned " + std::to_string(m_pruned) + " isolated concepts");
  }

  std::shared_ptr<fzi::semantic_scene_forests::SceneGraph> m_graph;
  rclcpp::Logger m_logger{rclcpp::get_logger("pruning_worker")};
  std::mutex m_stats_mutex;
  int64_t m_pruned{0};
  std::string m_last_error;
  std::chrono::duration<double> m_interval{10.0};
  std::jthread m_thread;
};

//! Every `<name>.interval_seconds`, deletes camera objects whose class is in `<name>.class_names`
//! and whose `last_seen` is more than `<name>.max_age_seconds` behind the node clock. The tracker
//! stops writing a deleted track until it retires (same as delete_object).
class StaleObjectPruningWorker : public IWorker
{
public:
  void initialize(rclcpp::Node& node,
                  std::shared_ptr<fzi::semantic_scene_forests::SceneGraph> graph,
                  const std::string& name,
                  diagnostic_updater::Updater& diagnostics) override
  {
    m_graph  = std::move(graph);
    m_clock  = node.get_clock();
    m_logger = node.get_logger().get_child(name);
    m_interval =
      std::chrono::duration<double>(node.declare_parameter(name + ".interval_seconds", 1.0));
    m_max_age =
      rclcpp::Duration::from_seconds(node.declare_parameter(name + ".max_age_seconds", 30.0));
    const auto CLASSES = node.declare_parameter(name + ".class_names", std::vector<std::string>{});
    m_classes          = {CLASSES.begin(), CLASSES.end()};
    if (m_interval.count() <= 0.0 || m_max_age.seconds() <= 0.0)
    {
      throw std::invalid_argument(name + ".interval_seconds and .max_age_seconds must be positive");
    }
    if (m_classes.empty())
    {
      throw std::invalid_argument(name + ".class_names must not be empty");
    }
    diagnostics.add(name + " health", this, &StaleObjectPruningWorker::onDiagnostic);
  }

  void start() override
  {
    m_thread = std::jthread([this](const std::stop_token& stop) { run(stop); });
  }

  void stop() override
  {
    m_thread.request_stop();
    if (m_thread.joinable())
    {
      m_thread.join();
    }
  }

private:
  void run(const std::stop_token& stop)
  {
    using fzi::semantic_scene_forests::ObjectNode;
    std::mutex mutex;
    std::condition_variable_any wake;
    std::unique_lock lock{mutex};
    while (true)
    {
      wake.wait_for(lock, stop, m_interval, [] { return false; });
      if (stop.stop_requested())
      {
        return;
      }
      const auto NOW = m_clock->now();
      int64_t pruned = 0;
      // ponytail: snapshot-then-remove; an object re-seen in between is still deleted. Add a
      // conditional remove to SceneGraph if that window ever matters.
      for (const auto& object : m_graph->getObjectNodes())
      {
        if (object.source == ObjectNode::SOURCE_MANUAL || !m_classes.contains(object.class_name) ||
            NOW - rclcpp::Time(object.last_seen, m_clock->get_clock_type()) <= m_max_age)
        {
          continue;
        }
        if (m_graph->removeNode(object.id))
        {
          RCLCPP_DEBUG(
            m_logger, "Pruned stale object %ld (%s)", object.id, object.class_name.c_str());
          ++pruned;
        }
      }
      const std::scoped_lock STATS_LOCK{m_stats_mutex};
      m_pruned += pruned;
    }
  }

  void onDiagnostic(diagnostic_updater::DiagnosticStatusWrapper& stat)
  {
    const std::scoped_lock LOCK{m_stats_mutex};
    stat.add("Pruned objects", m_pruned);
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK,
                 "Pruned " + std::to_string(m_pruned) + " stale objects");
  }

  std::shared_ptr<fzi::semantic_scene_forests::SceneGraph> m_graph;
  rclcpp::Clock::SharedPtr m_clock;
  rclcpp::Logger m_logger{rclcpp::get_logger("stale_object_pruning_worker")};
  std::unordered_set<std::string> m_classes;
  std::mutex m_stats_mutex;
  int64_t m_pruned{0};
  std::chrono::duration<double> m_interval{1.0};
  rclcpp::Duration m_max_age{0, 0};
  std::jthread m_thread;
};

} // namespace semantic_scene_forests_manager

PLUGINLIB_EXPORT_CLASS(semantic_scene_forests_manager::PruningWorker,
                       semantic_scene_forests_manager::IWorker)
PLUGINLIB_EXPORT_CLASS(semantic_scene_forests_manager::StaleObjectPruningWorker,
                       semantic_scene_forests_manager::IWorker)
