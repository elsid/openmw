#ifndef OPENMW_COMPONENTS_SCENEUTIL_WORKQUEUE_H
#define OPENMW_COMPONENTS_SCENEUTIL_WORKQUEUE_H

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <span>
#include <thread>
#include <vector>

namespace SceneUtil
{

    // Items with the same priority are taken from the queue in the order they are added
    enum class WorkItemPriority
    {
        // The item is taken after all the queued high priority items
        Normal,
        // The item is taken before all the queued normal priority items
        High,
    };

    enum class WorkItemOnStop
    {
        // WorkQueue::stop drops the item if it is not started
        Drop,
        // WorkQueue::stop waits until the item is done
        Run,
    };

    class WorkQueue;

    class WorkItem
    {
    public:
        explicit WorkItem(
            WorkItemPriority priority = WorkItemPriority::Normal, WorkItemOnStop onStop = WorkItemOnStop::Drop)
            : mPriority(priority)
            , mOnStop(onStop)
        {
        }

        virtual ~WorkItem() = default;

        WorkItemPriority getPriority() const { return mPriority; }

        WorkItemOnStop getOnStop() const { return mOnStop; }

        /// Override in a derived WorkItem to perform actual work.
        virtual void doWork() {}

        bool isDone() const;

        /// Wait until the work is completed. Usually called from the main thread.
        void waitTillDone();

        /// Internal use by the WorkQueue.
        void signalDone();

        /// Set abort flag in order to return from doWork() as soon as possible. May not be respected by all WorkItems.
        virtual void abort() {}

    private:
        friend class WorkQueue;

        const WorkItemPriority mPriority;
        const WorkItemOnStop mOnStop;
        std::atomic_bool mDone{ false };
        std::mutex mMutex;
        std::condition_variable mCondition;
        // The items to add to their queues once this one is done, guarded by mMutex
        std::vector<std::shared_ptr<WorkItem>> mDependents;
        // Set when the item is added with dependencies
        std::atomic_size_t mRemainingDependencies{ 0 };
        WorkQueue* mQueue = nullptr;

        // Returns false if this item is done, so the dependent doesn't need to wait for it
        bool addDependent(const std::shared_ptr<WorkItem>& dependent);
    };

    class WorkThread;

    /// @brief A work queue that users can push work items onto, to be completed by one or more background threads.
    /// @note Work items with the same priority will be processed in the order that they were given in, however
    /// if multiple work threads are involved then it is possible for a later item to complete before earlier items.
    class WorkQueue
    {
    public:
        WorkQueue(std::size_t workerThreads);
        ~WorkQueue();

        void start(std::size_t workerThreads);

        void stop();

        /// Add a new work item to the queue, after the queued items with the same or a higher priority.
        /// @par The work item's waitTillDone() method may be used by the caller to wait until the work is complete.
        void addWorkItem(std::shared_ptr<WorkItem> item);

        // Adds the item to the queue once all the dependencies are done, so it never waits for them in a work thread.
        // An item to run on stop can depend only on the ones to run on stop, as stop drops the others.
        void addWorkItemAfter(std::shared_ptr<WorkItem> item, std::span<const std::shared_ptr<WorkItem>> dependencies);

        /// Get the next work item from the queue, a high priority one first. If the queue is empty, waits until a
        /// new item is added.
        /// If the workqueue is in the process of being destroyed, may return nullptr.
        /// @par Used internally by the WorkThread.
        std::shared_ptr<WorkItem> removeWorkItem();

        size_t getNumItems() const;

        size_t getNumActiveThreads() const;

    private:
        friend class WorkItem;

        bool mIsReleased;
        std::deque<std::shared_ptr<WorkItem>> mHighPriorityItems;
        std::deque<std::shared_ptr<WorkItem>> mNormalPriorityItems;

        mutable std::mutex mMutex;
        std::condition_variable mCondition;

        std::vector<std::unique_ptr<WorkThread>> mThreads;

        void push(std::shared_ptr<WorkItem> item);
    };

    /// Internally used by WorkQueue.
    class WorkThread
    {
    public:
        WorkThread(WorkQueue& workQueue);

        ~WorkThread();

        bool isActive() const;

    private:
        WorkQueue* mWorkQueue;
        std::atomic<bool> mActive;
        std::thread mThread;

        void run();
    };

}

#endif
