#include <components/sceneutil/workqueue.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <future>
#include <memory>
#include <stdexcept>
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

            RecordingWorkItem(std::vector<int>& record, int value, WorkItemPriority priority = WorkItemPriority::Normal,
                WorkItemOnStop onStop = WorkItemOnStop::Drop)
                : WorkItem(priority, onStop)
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

        TEST(SceneUtilWorkQueueTest, itemsWithSamePriorityShouldBeDoneInOrderTheyAreAdded)
        {
            std::vector<int> record;
            WorkQueue queue(1);
            const auto blocking = startBlockingWorkItem(queue);
            const auto normal1 = std::make_shared<RecordingWorkItem>(record, 1);
            const auto high1 = std::make_shared<RecordingWorkItem>(record, 2, WorkItemPriority::High);
            const auto normal2 = std::make_shared<RecordingWorkItem>(record, 3);
            const auto high2 = std::make_shared<RecordingWorkItem>(record, 4, WorkItemPriority::High);
            queue.addWorkItem(normal1);
            queue.addWorkItem(high1);
            queue.addWorkItem(normal2);
            queue.addWorkItem(high2);

            blocking->mRelease.set_value();
            normal2->waitTillDone();

            EXPECT_EQ(record, (std::vector<int>{ 2, 4, 1, 3 }));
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

        TEST(SceneUtilWorkQueueTest, itemShouldBeDoneAfterItsDependencies)
        {
            std::vector<int> record;
            WorkQueue queue(1);
            const auto blocking = startBlockingWorkItem(queue);
            const auto first = std::make_shared<RecordingWorkItem>(record, 1);
            const auto second = std::make_shared<RecordingWorkItem>(record, 2);
            const auto dependent = std::make_shared<RecordingWorkItem>(record, 3);
            queue.addWorkItem(first);
            queue.addWorkItem(second);
            const std::shared_ptr<WorkItem> dependencies[] = { first, second };
            queue.addWorkItemAfter(dependent, dependencies);

            blocking->mRelease.set_value();
            dependent->waitTillDone();

            EXPECT_EQ(record, (std::vector<int>{ 1, 2, 3 }));
        }

        TEST(SceneUtilWorkQueueTest, highPriorityItemShouldNotWaitForDependenciesQueuedAfterIt)
        {
            std::vector<int> record;
            WorkQueue queue(1);
            const auto blocking = startBlockingWorkItem(queue);
            const auto dependency = std::make_shared<RecordingWorkItem>(record, 1);
            const auto dependent = std::make_shared<RecordingWorkItem>(record, 2, WorkItemPriority::High);
            queue.addWorkItem(dependency);
            const std::shared_ptr<WorkItem> dependencies[] = { dependency };
            queue.addWorkItemAfter(dependent, dependencies);

            EXPECT_EQ(queue.getNumItems(), std::size_t{ 1 });

            blocking->mRelease.set_value();
            dependent->waitTillDone();

            EXPECT_EQ(record, (std::vector<int>{ 1, 2 }));
        }

        TEST(SceneUtilWorkQueueTest, itemWithDoneDependenciesShouldBeAddedImmediately)
        {
            std::vector<int> record;
            WorkQueue queue(1);
            const auto dependency = std::make_shared<RecordingWorkItem>(record, 1);
            queue.addWorkItem(dependency);
            dependency->waitTillDone();
            const auto blocking = startBlockingWorkItem(queue);
            const auto dependent = std::make_shared<RecordingWorkItem>(record, 2);
            const std::shared_ptr<WorkItem> dependencies[] = { dependency };

            queue.addWorkItemAfter(dependent, dependencies);

            EXPECT_EQ(queue.getNumItems(), std::size_t{ 1 });
            blocking->mRelease.set_value();
        }

        TEST(SceneUtilWorkQueueTest, stopShouldRunItemsWaitingForDependencies)
        {
            std::vector<int> record;
            WorkQueue queue(1);
            const auto blocking = startBlockingWorkItem(queue);
            const auto dependency
                = std::make_shared<RecordingWorkItem>(record, 1, WorkItemPriority::Normal, WorkItemOnStop::Run);
            const auto dependent
                = std::make_shared<RecordingWorkItem>(record, 2, WorkItemPriority::Normal, WorkItemOnStop::Run);
            const auto dropped = std::make_shared<WorkItem>();
            queue.addWorkItem(dependency);
            const std::shared_ptr<WorkItem> dependencies[] = { dependency };
            queue.addWorkItemAfter(dependent, dependencies);
            queue.addWorkItem(dropped);

            std::thread stopping([&] { queue.stop(); });
            // Only the dependency is left in the queue once stop has dropped the item to drop
            const bool stopped = waitUntil([&] { return queue.getNumItems() == 1; });
            blocking->mRelease.set_value();
            stopping.join();

            EXPECT_TRUE(stopped);
            EXPECT_TRUE(dependent->isDone());
            EXPECT_EQ(record, (std::vector<int>{ 1, 2 }));
        }

        TEST(SceneUtilWorkQueueTest, itemToRunOnStopShouldNotDependOnItemToDrop)
        {
            WorkQueue queue(1);
            const std::shared_ptr<WorkItem> dependencies[] = { std::make_shared<WorkItem>() };

            EXPECT_THROW(queue.addWorkItemAfter(
                             std::make_shared<WorkItem>(WorkItemPriority::Normal, WorkItemOnStop::Run), dependencies),
                std::invalid_argument);
        }

        TEST(SceneUtilWorkQueueTest, constructorShouldThrowWithoutWorkerThreads)
        {
            EXPECT_THROW(WorkQueue(0), std::invalid_argument);
        }
    }
}
