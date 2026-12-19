#include "check.hpp"
#include "course.hpp"
#include "exchange.hpp"

using namespace dp;

int main() try {
    Course course;
    Telemetry sample;
    sample.captured = 100000;
    sample.paused = false;
    sample.engineGear = 1;
    auto command = course.next(11, 22, 33, sample);
    CHECK(command.instance == 11 && command.authorization == 22 && command.seq == 33);
    CHECK(command.issued == sample.captured && command.expires == 260000);
    CHECK(command.direction == 1 && command.throttle > 0 && command.steer != 0);

    sample.speedMps = 0.9;
    command = course.next(11, 22, 34, sample);
    CHECK(!command.throttle && command.brake > 0);

    sample.captured += 1000000;
    command = course.next(11, 22, 35, sample);
    CHECK(command.direction == -1 && !command.throttle && command.brake > 0);
    sample.engineGear = -1;
    sample.speedMps = -0.3;
    CHECK(course.next(11, 22, 36, sample).throttle > 0);
    sample.captured += 1000000;
    CHECK(course.next(11, 22, 37, sample).stop);

    sample.engineGear = 1;
    sample.speedMps = 0;
    CHECK(course.next(11, 23, 38, sample).direction == 1);
    sample.captured += 12000000;
    CHECK(course.next(11, 23, 39, sample).stop);

    sample.captured += 20000;
    CHECK(!course.next(11, 0, 40, sample).seq);
    sample.paused = true;
    CHECK(!course.next(11, 24, 41, sample).seq);

    sample.paused = false;
    CHECK(!course.next(11, sample.captured + 1, 42, sample).seq);

    Exchange exchange;
    exchange.connect(11);
    exchange.publish(11, 20, 22);
    Message request;
    request.instance = 11;
    request.seq = command.seq;
    exchange.request(request);
    CHECK(request.testAuthorization == 22 && request.attempt == 20);
    exchange.offer(request, command);
    CHECK(exchange.take().second == command);
    CHECK(!exchange.take().second.seq);
    exchange.offer(request, command);
    ++request.seq;
    CHECK(!exchange.offer(request, command));
    CHECK(!exchange.take().second.seq);
    command.seq = request.seq;
    exchange.offer(request, command);
    exchange.connect(12);
    exchange.offer(request, command);
    auto [peer, stale] = exchange.take();
    CHECK(peer == 12 && !stale.seq);
    exchange.request(request);
    CHECK(!request.testAuthorization && !request.attempt);
} catch (const std::exception& e) {
    std::cerr << e.what();
    return 1;
}
