#include <components/sceneutil/workqueue.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <memory>
#include <thread>
#include <vector>

namespace SceneUtil
{
    namespace
    {
        using namespace testing;

        struct BlockingWorkItem : WorkItem
        {
            std::promise<void> mStarted;
            std::promise<void> mRelease;

            void doWork() override
            {
                mStarted.set_value();
                mRelease.get_future().wait();
            }
        };

        struct RecordingWorkItem : WorkItem
        {
            std::vector<int>& mRecord;
            int mValue;

            RecordingWorkItem(std::vector<int>& record, int value, WorkItemPriority priority = WorkItemPriority::Normal)
                : WorkItem(priority)
                , mRecord(record)
                , mValue(value)
            {
            }

            void doWork() override { mRecord.push_back(mValue); }
        };

        std::shared_ptr<BlockingWorkItem> startBlockingWorkItem(WorkQueue& queue)
        {
            auto item = std::make_shared<BlockingWorkItem>();
            std::future<void> started = item->mStarted.get_future();
            queue.addWorkItem(item);
            started.wait();
            return item;
        }

        // Gives up after a while, so a broken queue fails the test instead of hanging it
        template <class Condition>
        bool waitUntil(Condition condition)
        {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (!condition())
            {
                if (std::chrono::steady_clock::now() > deadline)
                    return false;
                std::this_thread::yield();
            }
            return true;
        }

        TEST(SceneUtilWorkQueueTest, itemWithHighPriorityShouldBeDoneBeforeNormalOnes)
        {
            std::vector<int> record;
            WorkQueue queue(1);
            const auto blocking = startBlockingWorkItem(queue);
            const auto normal = std::make_shared<RecordingWorkItem>(record, 1);
            const auto high = std::make_shared<RecordingWorkItem>(record, 2, WorkItemPriority::High);
            queue.addWorkItem(normal);
            queue.addWorkItem(high);

            blocking->mRelease.set_value();
            normal->waitTillDone();

            EXPECT_EQ(record, (std::vector<int>{ 2, 1 }));
        }

        TEST(SceneUtilWorkQueueTest, stopShouldDropOrRunItemsAccordingToTheirOnStop)
        {
            WorkQueue queue(1);
            const auto blocking = startBlockingWorkItem(queue);
            const auto dropped = std::make_shared<WorkItem>();
            const auto toRun = std::make_shared<WorkItem>(WorkItemPriority::Normal, WorkItemOnStop::Run);
            queue.addWorkItem(dropped);
            queue.addWorkItem(toRun);

            std::thread stopping([&] { queue.stop(); });
            const bool droppedOnStop = waitUntil([&] { return queue.getNumItems() == 1; });
            blocking->mRelease.set_value();
            stopping.join();

            EXPECT_TRUE(droppedOnStop);
            EXPECT_FALSE(dropped->isDone());
            EXPECT_TRUE(toRun->isDone());
        }

        TEST(SceneUtilWorkQueueTest, stopShouldDropNotStartedItemsToDrop)
        {
            WorkQueue queue(1);
            const auto blocking = startBlockingWorkItem(queue);
            const auto normal = std::make_shared<WorkItem>();
            const auto high = std::make_shared<WorkItem>(WorkItemPriority::High);
            queue.addWorkItem(normal);
            queue.addWorkItem(high);

            std::thread stopping([&] { queue.stop(); });
            const bool droppedOnStop = waitUntil([&] { return queue.getNumItems() == 0; });
            blocking->mRelease.set_value();
            stopping.join();

            EXPECT_TRUE(droppedOnStop);
            EXPECT_FALSE(normal->isDone());
            EXPECT_FALSE(high->isDone());
        }
    }
}
