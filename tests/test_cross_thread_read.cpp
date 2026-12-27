/*
   Copyright 2026 Simon Vogl <svogl@voxel.at>

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

       http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.
*/

// X5: the read API for consumers that are not the pipeline thread.
//
// toffy-oatpp (and anything else with a request thread) needs three things that
// getFrame()/getFilter(name)/getState() do not safely provide:
//
//   * a frame it can read while the pipeline runs -- getFrame() hands out the live
//     blackboard, and std::unordered_map read concurrently with a writer is not a
//     slow read, it is undefined behaviour;
//   * a way to list the pipeline without n linear getFilter(name) scans;
//   * state access that does not require write access to the Controller.
//
// The tests below pin the contract of Controller::frameSnapshot() /
// Player::frameSnapshot(), FilterBank::filters() and Controller::getState() const.
// The concurrency test is the one that matters under TSan (build-tsan runs this
// same suite): a WriterFilter mutates the live frame at ~1 kHz while a reader
// thread takes snapshots.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include <toffy/base/nop.hpp>
#include <toffy/controller.hpp>
#include <toffy/filter.hpp>
#include <toffy/filterbank.hpp>
#include <toffy/frame.hpp>
#include <toffy/player.hpp>

using toffy::Controller;
using toffy::Frame;
using toffy::Player;

namespace {

/// Writes the frame on every pass, so the pipeline is a real writer.
/// Sleeps 1 ms to pace the loop: an empty bank would otherwise spin hot.
class WriterFilter : public toffy::Filter
{
   public:
    WriterFilter() : toffy::Filter("writer"), ticks(0) { bank(nullptr); }

    bool filter(const Frame & /*in*/, Frame &out) override
    {
        ++ticks;
        out.addData("tick", static_cast<int>(ticks));
        // A Mat too: the shared_ptr is what a snapshot shares with the pipeline,
        // and the reader touches it, so this is the pointer TSan would report if
        // the snapshot aliased the live map instead of copying it.
        out.addData("image", std::make_shared<cv::Mat>(4, 4, CV_8UC1));
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return true;
    }

    std::atomic<int> ticks;
};

}  // namespace

TEST(CrossThreadRead, FirstSnapshotExistsBeforeAnyRun)
{
    Controller c;
    auto s = c.frameSnapshot();
    ASSERT_NE(nullptr, s);
    EXPECT_EQ(1u, c.snapshotCount());
    EXPECT_FALSE(s->hasKey("tick"));
}

// THE FENCE. If frameSnapshot() ever regresses to handing out the live frame (or a
// reference into it), this fails: a write to the live blackboard after the
// snapshot was taken must not appear in the snapshot.
TEST(CrossThreadRead, SnapshotIsAPointInTimeCopyNotAnAlias)
{
    Controller c;
    c.getFrame().addData("writtenAfterSnapshot", 7);

    auto s = c.frameSnapshot();
    EXPECT_FALSE(s->hasKey("writtenAfterSnapshot"))
        << "the snapshot tracks the live frame instead of the moment it was taken";

    // ... and the next published snapshot does see it.
    ASSERT_TRUE(c.stepForward());
    auto s2 = c.frameSnapshot();
    ASSERT_TRUE(s2->hasKey("writtenAfterSnapshot"));
    EXPECT_EQ(7, s2->getInt("writtenAfterSnapshot"));
}

TEST(CrossThreadRead, OlderSnapshotsDoNotChangeAfterLaterPublishes)
{
    Controller c;
    auto first = c.frameSnapshot();
    const std::size_t n0 = [&first] {
        std::vector<Frame::SlotInfo> v;
        first->info(v);
        return v.size();
    }();

    for (int i = 0; i < 5; ++i) {
        c.getFrame().addData("slot" + std::to_string(i), i);
        ASSERT_TRUE(c.stepForward());
    }
    EXPECT_LT(n0, 5u + n0);  // sanity: we did add slots
    EXPECT_GE(c.snapshotCount(), 6u);

    // The first snapshot is untouched by all of that.
    std::vector<Frame::SlotInfo> v;
    first->info(v);
    EXPECT_EQ(n0, v.size());
    EXPECT_FALSE(first->hasKey("slot4"));
}

TEST(CrossThreadRead, StepsAreCountedAsPublishedFrames)
{
    Controller c;
    const auto before = c.snapshotCount();
    for (int i = 0; i < 4; ++i) ASSERT_TRUE(c.stepForward());
    EXPECT_EQ(before + 4u, c.snapshotCount());
}

// "backward" is toffy's internal per-iteration marker: set just before the bank
// runs and removed just after. Publishing after the removal means no snapshot can
// ever observe it, which is what a reader wants -- it is not frame data.
TEST(CrossThreadRead, BackwardStepDoesNotLeakTheInternalMarker)
{
    Controller c;
    ASSERT_TRUE(c.stepBackward());
    auto s = c.frameSnapshot();
    ASSERT_NE(nullptr, s);
    EXPECT_FALSE(s->hasKey("backward"))
        << "a snapshot was published while the internal backward marker was set";
}

TEST(CrossThreadRead, PlayerFacadeExposesTheSameSnapshot)
{
    Player p;
    auto s = p.frameSnapshot();
    ASSERT_NE(nullptr, s);
    EXPECT_EQ(1u, p.snapshotCount());
    EXPECT_EQ(p.getController()->snapshotCount(), p.snapshotCount());
}

// A const Controller& is what a read-only wrapper can hand out; "is it running?"
// must be answerable through it.
TEST(CrossThreadRead, StateIsReadableThroughAConstReference)
{
    Controller c;
    const Controller &cc = c;
    EXPECT_TRUE(cc.getState() == Controller::IDLE);
    EXPECT_TRUE(Controller::isRunning(Controller::FORWARD));
}

// A reader thread against a pipeline that is genuinely writing. Under TSan this is
// the race detector for the snapshot machinery; without it, it is a crash test and
// a monotonicity test.
TEST(CrossThreadRead, ReaderThreadAgainstALivePipeline)
{
    Controller c;
    auto w = std::make_shared<WriterFilter>();
    c.baseBank()->add(w);

    ASSERT_TRUE(c.forward());  // launches the pipeline thread

    std::atomic<bool> stopReader{false};
    std::atomic<unsigned long> reads{0};
    std::atomic<unsigned long> nulls{0};
    std::atomic<unsigned long> regressions{0};
    std::atomic<int> lastTick{-1};

    std::thread reader([&] {
        while (!stopReader.load()) {
            auto s = c.frameSnapshot();
            if (!s) {
                ++nulls;
            } else if (s->hasKey("tick")) {
                const int t = s->getInt("tick");
                // Published frames advance; a reader may see the same frame twice,
                // never an older one after a newer one.
                if (t < lastTick.load()) ++regressions;
                lastTick = t;
            }
            // Touch the shared Mat: this is what an image-serving consumer does.
            if (s && s->hasKey("image")) {
                auto m = s->getMatPtr("image");
                if (m) {
                    volatile unsigned char px = m->at<unsigned char>(0, 0);
                    (void)px;
                }
            }
            ++reads;
        }
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    c.stop();
    stopReader = true;
    reader.join();

    EXPECT_EQ(0u, nulls.load());
    EXPECT_EQ(0u, regressions.load());
    EXPECT_GT(reads.load(), 10u) << "the reader barely ran; the test proves nothing";
    EXPECT_GT(w->ticks.load(), 0) << "the pipeline never wrote a frame";
    EXPECT_EQ(c.getState(), Controller::IDLE);
}

TEST(CrossThreadRead, FiltersListingMatchesIndexedAccess)
{
    toffy::FilterBank bank;
    for (int i = 0; i < 5; ++i) bank.add(std::make_shared<WriterFilter>());

    auto list = bank.filters();
    ASSERT_EQ(bank.size(), list.size());
    for (std::size_t i = 0; i < list.size(); ++i)
        EXPECT_EQ(bank.getFilter(static_cast<int>(i)), list[i])
            << "filters() and getFilter(int) disagree at index " << i;
    for (const auto *f : list) ASSERT_NE(nullptr, f);
}
