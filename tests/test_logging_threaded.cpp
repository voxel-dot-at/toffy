// Regression net for toffy#16: concurrent logging must not corrupt the process.
//
// Why this exists as a test rather than as a note. On the deployed target, toffy::log crashed the
// process from eight threads -- alternating SIGSEGV and SIGABRT, torn log lines, a backtrace ending
// in `_int_free` inside log4cplus's DatePatternConverter -- while 17 of 21 tests passed and the same
// code was flawless on the development host. The cause was not in toffy: the log4cplus that was
// linked had been built single-threaded (zero pthread symbols) while toffy compiled against headers
// without LOG4CPLUS_SINGLE_THREADED, so the two disagreed about every internal lock. Nothing in the
// suite touched it, because nothing in the suite logged from more than one thread.
//
// What this test can assert: it cannot inspect log4cplus's internals, and the corruption it guards
// against is heap-level, so the assertion is survival plus completion. If the backend's threading
// does not match the headers, the process dies here on essentially any machine, loudly, instead of
// in a customer's pipeline with a stack that points at whatever allocator call happened to notice.
//
// The volume is deliberate. With a mismatched backend the first crash appeared well before 8x4000
// records, and low counts pass by luck on a lightly loaded machine.

#include <toffy/logging.hpp>

#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"

namespace {

constexpr int kThreads = 8;
constexpr int kRecords = 2000;

TEST(ConcurrentLogging, ManyThreadsManyRecordsProcessSurvives)
{
    // A channel per few threads, so both the handle lookup and the sink are contested.
    std::atomic<int> completed{0};
    std::vector<std::thread> workers;
    workers.reserve(kThreads);

    for (int t = 0; t < kThreads; ++t) {
        workers.emplace_back([t, &completed] {
            const toffy::log::logger& log =
                toffy::log::logger::get("threaded." + std::to_string(t % 3));
            for (int i = 0; i < kRecords; ++i) {
                log.info() << "thread " << t << " record " << i << " payload 0123456789";
            }
            ++completed;
        });
    }

    for (auto& worker : workers) {
        worker.join();
    }

    EXPECT_EQ(completed.load(), kThreads);
}

TEST(ConcurrentLogging, LevelsAndRootChannelContendedToo)
{
    // The cheap paths matter as much as the buffered ones: enabled() and effectiveLevel() are called
    // from filter code on every frame, from several lanes at once.
    std::atomic<int> seen{0};
    std::vector<std::thread> workers;
    workers.reserve(kThreads);

    for (int t = 0; t < kThreads; ++t) {
        workers.emplace_back([&seen] {
            for (int i = 0; i < kRecords; ++i) {
                if (toffy::log::enabled(toffy::log::level::debug)) {
                    toffy::log::logger::root().debug() << "contended debug line " << i;
                }
                if (toffy::log::logger::root().effectiveLevel() == toffy::log::level::trace) {
                    ++seen;
                }
            }
        });
    }

    for (auto& worker : workers) {
        worker.join();
    }

    // Whatever the level resolves to, every worker ran to the end without corrupting anything.
    EXPECT_LE(seen.load(), kThreads * kRecords);
}

}  // namespace
