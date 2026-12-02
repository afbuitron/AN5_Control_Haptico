// falcon_node: adquisición del Novint Falcon en ROS 2 (Fase 2 del proyecto).
//
// Usa el mismo puente que Unity (falcon_bridge.cpp): el bucle de E/S del
// dispositivo corre a 1 kHz en un hilo propio, con el centrado del mango y la
// fuerza aplicados localmente (no viajan por la red, así no hay inestabilidad).
// Este nodo solo publica el estado y recibe consignas:
//
// Publica (QoS por defecto, salvo calibración):
//   /falcon/position            geometry_msgs/Vector3   posición del mango, mm, ejes del Falcon
//   /falcon/buttons             std_msgs/UInt32         máscara de botones (bit0 PLUS, bit1 FORWARD,
//                                                       bit2 CENTER, bit3 MINUS); 0 mientras se calibra
//   /falcon/joy                 sensor_msgs/Joy         lo mismo en formato estándar (axes en m)
//   /falcon/status              std_msgs/String         OK | ESPERANDO_DISPOSITIVO | SIN_DATOS | CALIBRANDO
//   /falcon/calibration         std_msgs/String         calibración vigente (transient_local)
//   /falcon/calibration_status  std_msgs/String         instrucciones y resultado del asistente
// Suscribe:
//   /falcon/force               geometry_msgs/Vector3   fuerza externa (N, ejes del Falcon); el
//                                                       puente la anula si no llega en 250 ms
//   /falcon/center_hold         std_msgs/Bool           activar/desactivar el centrado del mango
//   /falcon/calibration_cmd     std_msgs/String         "iniciar" | "cancelar" (lo usa Unity, tecla F10)
// Servicios:
//   /falcon/calibrate           std_srvs/Trigger        inicia el asistente de calibración
//   /falcon/calibrate_cancel    std_srvs/Trigger        lo cancela
//
// El dispositivo USB solo lo puede abrir un proceso: si Unity lo tiene abierto
// (modo Nativo) el nodo publica ESPERANDO_DISPOSITIVO y reintenta cada
// init_retry_s; Unity en modo Auto lo libera al ver este nodo vivo.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "an5_falcon/falcon_bridge.h"

using namespace std::chrono_literals;

namespace
{
struct Calibration
{
  bool valid = false;
  std::array<double, 3> center_mm{0.0, 0.0, 110.0};
  std::array<int, 3> axis_map{-1, 3, 2};  // mismo significado que falconAxisMap en Unity
  std::array<double, 3> min_mm{0.0, 0.0, 0.0};
  std::array<double, 3> max_mm{0.0, 0.0, 0.0};
  std::string fecha;
  int version = 0;
};

std::string expand_home(const std::string & path)
{
  if (!path.empty() && path[0] == '~') {
    const char * home = std::getenv("HOME");
    if (home) return std::string(home) + path.substr(1);
  }
  return path;
}

std::string csv3(const std::array<double, 3> & v, int prec = 2)
{
  std::ostringstream o;
  o.setf(std::ios::fixed);
  o.precision(prec);
  o << v[0] << "," << v[1] << "," << v[2];
  return o.str();
}

std::string csv3i(const std::array<int, 3> & v)
{
  std::ostringstream o;
  o << v[0] << "," << v[1] << "," << v[2];
  return o.str();
}

bool parse3(const std::string & text, std::array<double, 3> & out)
{
  std::string s = text;
  for (char & c : s) if (c == '[' || c == ']' || c == ',') c = ' ';
  std::istringstream in(s);
  return static_cast<bool>(in >> out[0] >> out[1] >> out[2]);
}

std::string now_iso()
{
  std::time_t t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S", std::localtime(&t));
  return buf;
}
}  // namespace

class FalconNode : public rclcpp::Node
{
public:
  FalconNode()
  : Node("falcon_node")
  {
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 125.0);
    center_hold_enabled_ = declare_parameter<bool>("center_hold_enabled", true);
    center_stiffness_ = declare_parameter<double>("center_stiffness_n_per_m", 80.0);
    center_damping_ = declare_parameter<double>("center_damping_ns_per_m", 4.0);
    center_max_force_ = declare_parameter<double>("center_max_force_n", 6.0);
    gravity_comp_ = declare_parameter<double>("center_gravity_comp_n", 0.0);
    force_limit_ = declare_parameter<double>("force_limit_n", 10.0);
    init_retry_s_ = declare_parameter<double>("init_retry_s", 2.0);
    stale_warn_s_ = declare_parameter<double>("stale_warn_s", 10.0);
    calibration_file_ = expand_home(
      declare_parameter<std::string>("calibration_file", "~/.config/an5/falcon_calibration.yaml"));
    std::vector<double> default_center =
      declare_parameter<std::vector<double>>("default_center_mm", {0.0, 0.0, 110.0});
    if (default_center.size() == 3) {
      calib_.center_mm = {default_center[0], default_center[1], default_center[2]};
    }

    LoadCalibration();

    pub_pos_ = create_publisher<geometry_msgs::msg::Vector3>("/falcon/position", 10);
    pub_buttons_ = create_publisher<std_msgs::msg::UInt32>("/falcon/buttons", 10);
    pub_joy_ = create_publisher<sensor_msgs::msg::Joy>("/falcon/joy", 10);
    pub_status_ = create_publisher<std_msgs::msg::String>("/falcon/status", 10);
    pub_calib_status_ = create_publisher<std_msgs::msg::String>("/falcon/calibration_status", 10);
    pub_calib_ = create_publisher<std_msgs::msg::String>(
      "/falcon/calibration", rclcpp::QoS(1).transient_local().reliable());

    sub_force_ = create_subscription<geometry_msgs::msg::Vector3>(
      "/falcon/force", 10, [this](const geometry_msgs::msg::Vector3 & m) { OnForce(m); });
    sub_hold_ = create_subscription<std_msgs::msg::Bool>(
      "/falcon/center_hold", 10, [this](const std_msgs::msg::Bool & m) {
        hold_requested_ = m.data;
        ApplyCenterHold();
      });

    sub_calib_cmd_ = create_subscription<std_msgs::msg::String>(
      "/falcon/calibration_cmd", 10, [this](const std_msgs::msg::String & m) {
        if (m.data == "iniciar") {
          std_srvs::srv::Trigger::Response r;
          StartCalibration(r);
          if (!r.success) CalibStatus("No se pudo iniciar: " + r.message);
        } else if (m.data == "cancelar") {
          cancel_calibration_ = true;
        }
      });

    srv_calibrate_ = create_service<std_srvs::srv::Trigger>(
      "/falcon/calibrate",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) { StartCalibration(*res); });
    srv_cancel_ = create_service<std_srvs::srv::Trigger>(
      "/falcon/calibrate_cancel",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        cancel_calibration_ = true;
        res->success = calibrating_.load();
        res->message = res->success ? "cancelando calibración" : "no hay calibración en curso";
      });

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz_));
    pub_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() { PublishState(); });
    status_timer_ = create_wall_timer(500ms, [this]() { PublishStatus(); });

    running_ = true;
    init_thread_ = std::thread([this]() { InitLoop(); });
    PublishCalibration();
    RCLCPP_INFO(get_logger(), "falcon_node listo: publicando a %.0f Hz; calibración: %s",
      publish_rate_hz_, calib_.valid ? calibration_file_.c_str() : "por defecto (sin archivo)");
  }

  ~FalconNode() override
  {
    running_ = false;
    cancel_calibration_ = true;
    if (calib_thread_.joinable()) calib_thread_.join();
    if (init_thread_.joinable()) init_thread_.join();
    if (device_ready_) {
      falcon_set_force(0.0, 0.0, 0.0);
      falcon_shutdown();
    }
  }

private:
  // ------------------------------------------------------------ dispositivo
  void InitLoop()
  {
    while (running_ && rclcpp::ok()) {
      if (!device_ready_) {
        bool ok = false;
        try {
          ok = falcon_init();
        } catch (...) {
          ok = false;
        }
        if (ok) {
          device_ready_ = true;
          stale_since_ = std::chrono::steady_clock::now();
          ApplyCenterHold();
          RCLCPP_INFO(get_logger(), "Falcon inicializado (bucle de E/S a 1 kHz).");
        } else if (!warned_waiting_) {
          warned_waiting_ = true;
          RCLCPP_WARN(get_logger(),
            "No se pudo abrir el Falcon (desconectado, sin calibrar o abierto por Unity en "
            "modo Nativo). Reintentando cada %.1f s.", init_retry_s_);
        }
      }
      auto until = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(init_retry_s_));
      while (running_ && std::chrono::steady_clock::now() < until) std::this_thread::sleep_for(50ms);
    }
  }

  std::array<double, 3> CenterMeters() const
  {
    return {calib_.center_mm[0] * 0.001, calib_.center_mm[1] * 0.001, calib_.center_mm[2] * 0.001};
  }

  void ApplyCenterHold()
  {
    if (!device_ready_) return;
    std::lock_guard<std::mutex> lock(calib_mutex_);
    const bool enabled = center_hold_enabled_ && hold_requested_ && !calibrating_;
    const auto c = CenterMeters();
    falcon_set_center_hold(enabled ? 1 : 0, c[0], c[1], c[2], center_stiffness_, center_damping_,
      center_max_force_, gravity_comp_);
  }

  void OnForce(const geometry_msgs::msg::Vector3 & m)
  {
    if (!device_ready_ || calibrating_) return;
    auto clamp = [this](double v) {
        if (!std::isfinite(v)) return 0.0;
        return std::max(-force_limit_, std::min(force_limit_, v));
      };
    falcon_set_force(clamp(m.x), clamp(m.y), clamp(m.z));
  }

  // ------------------------------------------------------------ publicación
  void PublishState()
  {
    if (!device_ready_) return;
    double x = 0, y = 0, z = 0;
    falcon_get_pos(&x, &y, &z);
    const unsigned int mask = falcon_get_button_mask() & 0x0F;
    const std::array<double, 3> mm{x * 1000.0, y * 1000.0, z * 1000.0};

    {
      std::lock_guard<std::mutex> lock(sample_mutex_);
      last_mm_ = mm;
      last_mask_ = mask;
      if (mask != 0) any_button_seen_ = true;
    }
    button_mask_ = mask;

    // Falcon sin la fuente externa: la posición queda congelada bit a bit.
    const auto now = std::chrono::steady_clock::now();
    if (mm != stale_ref_ || mask != 0) {
      stale_ref_ = mm;
      stale_since_ = now;
      stale_ = false;
    } else if (std::chrono::duration<double>(now - stale_since_).count() > stale_warn_s_) {
      if (!stale_) {
        RCLCPP_WARN(get_logger(),
          "El Falcon no envía datos nuevos desde hace %.0f s: revisa que su fuente de "
          "alimentación esté enchufada; luego reconecta el USB.", stale_warn_s_);
      }
      stale_ = true;
    }

    const bool calibrating = calibrating_;
    geometry_msgs::msg::Vector3 p;
    p.x = mm[0];
    p.y = mm[1];
    p.z = mm[2];
    pub_pos_->publish(p);

    std_msgs::msg::UInt32 b;
    b.data = calibrating ? 0u : mask;  // durante la calibración los botones no mueven el robot
    pub_buttons_->publish(b);

    sensor_msgs::msg::Joy j;
    j.header.stamp = now_ros();
    j.header.frame_id = "falcon";
    j.axes = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
    j.buttons.resize(4);
    for (int i = 0; i < 4; ++i) j.buttons[i] = (!calibrating && (mask & (1u << i))) ? 1 : 0;
    pub_joy_->publish(j);
  }

  rclcpp::Time now_ros() { return get_clock()->now(); }

  void PublishStatus()
  {
    std_msgs::msg::String s;
    if (!device_ready_) s.data = "ESPERANDO_DISPOSITIVO";
    else if (calibrating_) s.data = "CALIBRANDO";
    else if (stale_) s.data = "SIN_DATOS";
    else s.data = "OK";
    pub_status_->publish(s);

    // La calibración se reenvía cada 2 s además de ser transient_local: rosbridge
    // no siempre respeta la durabilidad al suscribirse.
    if (++status_ticks_ % 4 == 0) PublishCalibration();
  }

  void PublishCalibration()
  {
    std::lock_guard<std::mutex> lock(calib_mutex_);
    std_msgs::msg::String s;
    std::ostringstream o;
    o << "valid=" << (calib_.valid ? 1 : 0)
      << ";center_mm=" << csv3(calib_.center_mm)
      << ";axis_map=" << csv3i(calib_.axis_map)
      << ";min_mm=" << csv3(calib_.min_mm)
      << ";max_mm=" << csv3(calib_.max_mm)
      << ";fecha=" << calib_.fecha
      << ";version=" << calib_.version;
    s.data = o.str();
    pub_calib_->publish(s);
  }

  void CalibStatus(const std::string & text)
  {
    std_msgs::msg::String s;
    s.data = text;
    pub_calib_status_->publish(s);
    RCLCPP_INFO(get_logger(), "[CALIBRACIÓN] %s", text.c_str());
  }

  // ------------------------------------------------------------ calibración
  void StartCalibration(std_srvs::srv::Trigger::Response & res)
  {
    if (!device_ready_) {
      res.success = false;
      res.message = "el Falcon no está inicializado";
      return;
    }
    if (calibrating_) {
      res.success = false;
      res.message = "ya hay una calibración en curso";
      return;
    }
    if (calib_thread_.joinable()) calib_thread_.join();
    cancel_calibration_ = false;
    calibrating_ = true;
    ApplyCenterHold();  // sin centrado: el mango se mueve libre durante la calibración
    calib_thread_ = std::thread([this]() { CalibrationWizard(); });
    res.success = true;
    res.message = "calibración iniciada: sigue las instrucciones de /falcon/calibration_status";
  }

  std::array<double, 3> SampleMean(double seconds)
  {
    std::array<double, 3> acc{0, 0, 0};
    int n = 0;
    auto until = std::chrono::steady_clock::now() + std::chrono::duration_cast<
      std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
    while (std::chrono::steady_clock::now() < until) {
      {
        std::lock_guard<std::mutex> lock(sample_mutex_);
        for (int i = 0; i < 3; ++i) acc[i] += last_mm_[i];
      }
      ++n;
      std::this_thread::sleep_for(10ms);
    }
    for (double & v : acc) v /= std::max(1, n);
    return acc;
  }

  // Espera una pulsación (flanco de subida de cualquier botón) y devuelve la
  // posición media en ese momento. false = cancelado o tiempo agotado.
  bool WaitPress(std::array<double, 3> & pos, double timeout_s = 90.0)
  {
    // Esperar a que se suelten todos los botones.
    auto t0 = std::chrono::steady_clock::now();
    while (true) {
      if (cancel_calibration_ || !running_) return false;
      {
        std::lock_guard<std::mutex> lock(sample_mutex_);
        if (last_mask_ == 0) break;
      }
      std::this_thread::sleep_for(10ms);
    }
    while (true) {
      if (cancel_calibration_ || !running_) return false;
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() > timeout_s) {
        return false;
      }
      {
        std::lock_guard<std::mutex> lock(sample_mutex_);
        if (last_mask_ != 0) {
          pos = last_mm_;
          return true;
        }
      }
      std::this_thread::sleep_for(5ms);
    }
  }

  // Eje del Falcon dominante en el desplazamiento: devuelve ±(1..3) o 0 si el
  // movimiento es demasiado corto o ambiguo.
  static int DominantAxis(const std::array<double, 3> & d, std::string & why)
  {
    int k = 0;
    for (int i = 1; i < 3; ++i) if (std::fabs(d[i]) > std::fabs(d[k])) k = i;
    double second = 0;
    for (int i = 0; i < 3; ++i) if (i != k) second = std::max(second, std::fabs(d[i]));
    if (std::fabs(d[k]) < 15.0) {
      why = "movimiento muy corto (" + std::to_string(static_cast<int>(std::fabs(d[k]))) +
        " mm, mínimo 15)";
      return 0;
    }
    if (std::fabs(d[k]) < 2.0 * second) {
      why = "movimiento en diagonal: muévelo más recto en una sola dirección";
      return 0;
    }
    return (d[k] > 0 ? 1 : -1) * (k + 1);
  }

  void CalibrationWizard()
  {
    Calibration result;
    std::array<double, 3> pos{};
    bool ok = true;
    std::string error;

    CalibStatus("PASO 1/5: lleva el mango a la posición central cómoda de trabajo y pulsa "
      "cualquier botón.");
    if (!WaitPress(pos)) ok = false;
    if (ok) {
      result.center_mm = SampleMean(0.3);
      CalibStatus("Centro capturado: (" + csv3(result.center_mm, 1) + ") mm.");
    }

    // Direcciones del ROBOT (marco de la base del AN5): +Y = de la base hacia la
    // mesa de trabajo, +X = a la derecha mirando desde la base hacia la mesa,
    // +Z = arriba. Es el mismo marco que usa FalconCartesianController.
    const char * prompts[3] = {
      "PASO 2/5: desde el centro, mueve el mango unos 3-4 cm hacia donde debe ir el robot en +X "
      "(a la DERECHA mirando desde la base del robot hacia la mesa) y pulsa un botón.",
      "PASO 3/5: vuelve al centro, mueve el mango unos 3-4 cm hacia donde debe ir el robot en +Y "
      "(ALEJÁNDOSE de la base del robot, hacia la mesa) y pulsa un botón.",
      "PASO 4/5: vuelve al centro, mueve el mango unos 3-4 cm hacia donde debe ir el robot en +Z "
      "(hacia ARRIBA) y pulsa un botón."};
    for (int axis = 0; axis < 3 && ok; ++axis) {
      int spec = 0;
      for (int attempt = 0; attempt < 3 && spec == 0 && ok; ++attempt) {
        CalibStatus(prompts[axis]);
        if (!WaitPress(pos)) {
          ok = false;
          break;
        }
        std::array<double, 3> d{pos[0] - result.center_mm[0], pos[1] - result.center_mm[1],
          pos[2] - result.center_mm[2]};
        std::string why;
        spec = DominantAxis(d, why);
        if (spec == 0) CalibStatus("No válido: " + why + ". Repite el paso.");
      }
      if (ok && spec == 0) {
        ok = false;
        error = "no se pudo identificar el eje tras 3 intentos";
      }
      if (ok) {
        result.axis_map[axis] = spec;
        static const char * names[3] = {"X", "Y", "Z"};
        CalibStatus(std::string("Robot +") + names[axis] + " = " + (spec < 0 ? "-" : "+") +
          "eje " + std::to_string(std::abs(spec)) + " del Falcon.");
      }
    }
    if (ok) {
      const int a = std::abs(result.axis_map[0]), b = std::abs(result.axis_map[1]),
        c = std::abs(result.axis_map[2]);
      if (a == b || b == c || a == c) {
        ok = false;
        error = "dos direcciones del robot salieron en el mismo eje del Falcon (" +
          csv3i(result.axis_map) + ")";
      }
    }

    if (ok) {
      CalibStatus("PASO 5/5: recorre TODO el espacio del mango (todas las direcciones) durante "
        "6 segundos. Empieza ya.");
      result.min_mm = {1e9, 1e9, 1e9};
      result.max_mm = {-1e9, -1e9, -1e9};
      auto until = std::chrono::steady_clock::now() + 6s;
      while (std::chrono::steady_clock::now() < until && !cancel_calibration_) {
        {
          std::lock_guard<std::mutex> lock(sample_mutex_);
          for (int i = 0; i < 3; ++i) {
            result.min_mm[i] = std::min(result.min_mm[i], last_mm_[i]);
            result.max_mm[i] = std::max(result.max_mm[i], last_mm_[i]);
          }
        }
        std::this_thread::sleep_for(10ms);
      }
      if (cancel_calibration_) ok = false;
    }

    if (ok) {
      result.valid = true;
      result.fecha = now_iso();
      {
        std::lock_guard<std::mutex> lock(calib_mutex_);
        result.version = calib_.version + 1;
        calib_ = result;
      }
      const bool saved = SaveCalibration();
      PublishCalibration();
      CalibStatus(std::string("COMPLETADA: centro=(") + csv3(result.center_mm, 1) +
        ") mm, axis_map=(" + csv3i(result.axis_map) + "), rango min=(" +
        csv3(result.min_mm, 0) + ") max=(" + csv3(result.max_mm, 0) + ") mm" +
        (saved ? ". Guardada en " + calibration_file_ : ". AVISO: no se pudo guardar el archivo") +
        ".");
    } else {
      CalibStatus(std::string("CANCELADA") + (error.empty() ? "" : ": " + error) +
        ". Se mantiene la calibración anterior.");
    }
    calibrating_ = false;
    ApplyCenterHold();
  }

  // ------------------------------------------------------------ archivo
  bool SaveCalibration()
  {
    try {
      std::filesystem::path p(calibration_file_);
      if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
      std::ofstream f(calibration_file_);
      if (!f) return false;
      std::lock_guard<std::mutex> lock(calib_mutex_);
      f << "# Calibración del Novint Falcon para el AN5 (generada por an5_falcon/falcon_node)\n"
        << "# axis_map: para cada eje del robot (X, Y, Z), eje del Falcon (1=X, 2=Y, 3=Z) y signo.\n"
        << "fecha: \"" << calib_.fecha << "\"\n"
        << "version: " << calib_.version << "\n"
        << "center_mm: [" << csv3(calib_.center_mm) << "]\n"
        << "axis_map: [" << csv3i(calib_.axis_map) << "]\n"
        << "min_mm: [" << csv3(calib_.min_mm) << "]\n"
        << "max_mm: [" << csv3(calib_.max_mm) << "]\n";
      return static_cast<bool>(f);
    } catch (...) {
      return false;
    }
  }

  void LoadCalibration()
  {
    std::ifstream f(calibration_file_);
    if (!f) return;
    Calibration c = calib_;
    std::string line;
    int fields = 0;
    while (std::getline(f, line)) {
      const auto colon = line.find(':');
      if (line.empty() || line[0] == '#' || colon == std::string::npos) continue;
      const std::string key = line.substr(0, colon);
      const std::string val = line.substr(colon + 1);
      std::array<double, 3> v{};
      if (key == "center_mm" && parse3(val, v)) { c.center_mm = v; ++fields; }
      else if (key == "min_mm" && parse3(val, v)) { c.min_mm = v; }
      else if (key == "max_mm" && parse3(val, v)) { c.max_mm = v; }
      else if (key == "axis_map" && parse3(val, v)) {
        c.axis_map = {static_cast<int>(v[0]), static_cast<int>(v[1]), static_cast<int>(v[2])};
        ++fields;
      } else if (key == "version") { c.version = std::atoi(val.c_str()); }
      else if (key == "fecha") {
        std::string s = val;
        s.erase(std::remove(s.begin(), s.end(), '"'), s.end());
        s.erase(0, s.find_first_not_of(' '));
        c.fecha = s;
      }
    }
    if (fields == 2) {
      c.valid = true;
      calib_ = c;
    } else {
      RCLCPP_WARN(get_logger(), "Archivo de calibración incompleto, se ignora: %s",
        calibration_file_.c_str());
    }
  }

  // ------------------------------------------------------------ miembros
  double publish_rate_hz_, center_stiffness_, center_damping_, center_max_force_, gravity_comp_;
  double force_limit_, init_retry_s_, stale_warn_s_;
  bool center_hold_enabled_;
  std::string calibration_file_;

  std::atomic<bool> running_{false};
  std::atomic<bool> device_ready_{false};
  std::atomic<bool> hold_requested_{true};
  std::atomic<bool> calibrating_{false};
  std::atomic<bool> cancel_calibration_{false};
  std::atomic<unsigned int> button_mask_{0};
  bool warned_waiting_ = false;
  int status_ticks_ = 0;

  std::mutex sample_mutex_;
  std::array<double, 3> last_mm_{0, 0, 0};
  unsigned int last_mask_ = 0;
  bool any_button_seen_ = false;

  std::array<double, 3> stale_ref_{0, 0, 0};
  std::chrono::steady_clock::time_point stale_since_ = std::chrono::steady_clock::now();
  bool stale_ = false;

  std::mutex calib_mutex_;
  Calibration calib_;

  std::thread init_thread_;
  std::thread calib_thread_;

  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_pos_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr pub_buttons_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr pub_joy_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_calib_status_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_calib_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_force_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_hold_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_calib_cmd_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_calibrate_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_cancel_;
  rclcpp::TimerBase::SharedPtr pub_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FalconNode>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
