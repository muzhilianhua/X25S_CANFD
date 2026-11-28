// Host simulator: the real firmware (src/main.cpp) built against the test stubs,
// driven in real time against the bench-fitted motor model, exposed as a pty
// serial port so the GUI talks to the actual command parser.
//
//   bash tools/sim/build.sh && ./tools/sim/x25s-sim
//   -> prints "SIM_PORT /dev/ttysNNN"; open that port in the GUI.
//   stdin: "push <N*m>" presses on the output like a hand (force fades to zero
//   20 deg from where the push started), "push 0" releases.
#include "../../src/main.cpp"
#include "../../tests/motor_model.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace {
int openPty(std::string &slavePath, int &slaveFd) {
  const int master = posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) return -1;
  slavePath = ptsname(master);
  // Keep one slave handle open so the master never sees EOF between GUI sessions.
  slaveFd = open(slavePath.c_str(), O_RDWR | O_NOCTTY);
  if (slaveFd < 0) return -1;
  termios t{};
  tcgetattr(slaveFd, &t);
  cfmakeraw(&t);
  tcsetattr(slaveFd, TCSANOW, &t);
  fcntl(master, F_SETFL, fcntl(master, F_GETFL) | O_NONBLOCK);
  return master;
}
CANFDMessage toMessage(const vaxor::Frame &f, uint32_t at) {
  CANFDMessage m;
  m.id = f.id; m.ext = false; m.type = CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH; m.len = f.len;
  memcpy(m.data, f.data, f.len);
  m.rxTimestampValid = true; m.rxMillis = at;
  return m;
}
} // namespace

int main(int argc, char **argv) {
  (void)argc; (void)argv;
  double pushNm = 0, pushFromDeg = 0;
  constexpr double HAND_TRAVEL_OUT_DEG = 20, RATIO = 50, EFF = 0.6;
  fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK);
  std::string stdinLine;
  std::string path; int slave = -1;
  const int master = openPty(path, slave);
  if (master < 0) { std::perror("pty"); return 1; }
  std::printf("SIM_PORT %s\n", path.c_str());
  std::fflush(stdout);

  vaxor::MotorModel model;
  Serial.freeBytes = 0;
  setup();
  size_t seen = 0;
  const auto start = std::chrono::steady_clock::now();
  const uint32_t t0 = millis();
  char buf[512];
  for (;;) {
    // Host -> firmware serial.
    const ssize_t got = read(master, buf, sizeof(buf));
    for (ssize_t i = 0; i < got; ++i) Serial.input.push_back(buf[i]);

    // Firmware CAN TX -> model; model feedback -> firmware CAN RX.
    // The drive replies with its state just before the new target takes effect.
    bool reply = false;
    vaxor::Frame replyFrame;
    for (; seen < can.sent.size(); ++seen) {
      vaxor::Frame f; f.id = uint16_t(can.sent[seen].frame.id); f.len = can.sent[seen].frame.len;
      memcpy(f.data, can.sent[seen].frame.data, f.len);
      if (model.control(f, config::NODE)) continue;
      const vaxor::Frame before = model.feedback(config::NODE, false);
      if (model.decodeTarget(f, config::NODE)) { reply = true; replyFrame = before; }
    }
    can.sent.clear(); seen = 0;
    char c;
    while (read(STDIN_FILENO, &c, 1) == 1) {
      if (c != '\n') { stdinLine += c; continue; }
      double nm = 0;
      if (std::sscanf(stdinLine.c_str(), "push %lf", &nm) == 1) {
        pushNm = nm; pushFromDeg = model.deg;
        std::printf("SIM_PUSH %.3f N*m\n", nm); std::fflush(stdout);
      }
      stdinLine.clear();
    }
    // Hand model: output torque fades linearly over HAND_TRAVEL_OUT_DEG of motion.
    const double travel = std::abs(model.deg - pushFromDeg) / RATIO;
    const double fade = travel >= HAND_TRAVEL_OUT_DEG ? 0.0 : 1.0 - travel / HAND_TRAVEL_OUT_DEG;
    model.extNm = pushNm * fade / (RATIO * EFF);
    for (int k = 0; k < 10; ++k) model.step(1e-4);
    if (reply) can.received.push_back(toMessage(replyFrame, millis()));
    if (millis() % 20 == 0) can.received.push_back(toMessage(model.feedback(config::NODE, true), millis()));

    Serial.freeBytes = 4096; // USB full-speed CDC budget per millisecond, generous
    loop();                  // advances the stub clock by 1 ms via delay(1)
    if (!Serial.output.empty()) {
      const ssize_t w = write(master, Serial.output.data(), Serial.output.size());
      if (w > 0) Serial.output.erase(0, size_t(w));
      if (Serial.output.size() > (1u << 20)) Serial.output.clear(); // nobody reading
    }
    // Pace to wall clock.
    const auto due = start + std::chrono::milliseconds(millis() - t0);
    std::this_thread::sleep_until(due);
  }
}
