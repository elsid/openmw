#include <components/sceneutil/workqueue.hpp>

#include <gtest/gtest.h>

#include <future>
#include <memory>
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
    }
}
