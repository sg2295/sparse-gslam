#include "visualizer.h"
#include "config_loader.h"
#include "drone.h"

struct Visualizer::Impl {
    Impl(Drone&, const SlamConfig&) {}
    void visualize_landmarks(double) {}
    void start(int) {}
    void stop() {}
};

Visualizer::Visualizer(Drone& drone, const SlamConfig& config) noexcept : impl(new Impl(drone, config)) {}

Visualizer::~Visualizer() = default;

void Visualizer::visualize_landmarks(double stamp) {
    (void)stamp;
    impl->visualize_landmarks(stamp);
}

void Visualizer::start(int rate) {
    impl->start(rate);
}

void Visualizer::stop() {
    impl->stop();
}
