#include "workqueue.hpp"

#include <components/debug/debuglog.hpp>

#include <format>
#include <numeric>
#include <stdexcept>

namespace SceneUtil
{

    void WorkItem::waitTillDone()
    {
        if (mDone)
            return;

        std::unique_lock<std::mutex> lock(mMutex);
        while (!mDone)
        {
            mCondition.wait(lock);
        }
    }

    void WorkItem::signalDone()
    {
        std::vector<std::shared_ptr<WorkItem>> dependents;
        {
            std::unique_lock<std::mutex> lock(mMutex);
            mDone = true;
            dependents = std::move(mDependents);
        }
        mCondition.notify_all();
        for (std::shared_ptr<WorkItem>& dependent : dependents)
            if (--dependent->mRemainingDependencies == 0)
            {
                WorkQueue& queue = *dependent->mQueue;
                queue.push(std::move(dependent));
            }
    }

    bool WorkItem::addDependent(const std::shared_ptr<WorkItem>& dependent)
    {
        const std::lock_guard lock(mMutex);
        if (mDone)
            return false;
        mDependents.push_back(dependent);
        return true;
    }

    bool WorkItem::isDone() const
    {
        return mDone;
    }

    WorkQueue::WorkQueue(std::size_t workerThreads)
        : mIsReleased(false)
    {
        start(workerThreads);
    }

    WorkQueue::~WorkQueue()
    {
        stop();
    }

    void WorkQueue::start(std::size_t workerThreads)
    {
        if (workerThreads < 1)
            throw std::invalid_argument(
                std::format("Invalid number of work queue threads: {}, expected at least 1", workerThreads));
        {
            const std::lock_guard lock(mMutex);
            mIsReleased = false;
        }
        while (mThreads.size() < workerThreads)
            mThreads.emplace_back(std::make_unique<WorkThread>(*this));
    }

    void WorkQueue::stop()
    {
        {
            std::unique_lock<std::mutex> lock(mMutex);
            // The threads run the other items before they exit
            const auto isToDrop
                = [](const std::shared_ptr<WorkItem>& item) { return item->getOnStop() == WorkItemOnStop::Drop; };
            std::erase_if(mHighPriorityItems, isToDrop);
            std::erase_if(mNormalPriorityItems, isToDrop);
            mIsReleased = true;
            mCondition.notify_all();
        }

        mThreads.clear();
    }

    void WorkQueue::addWorkItem(std::shared_ptr<WorkItem> item)
    {
        if (item->isDone())
        {
            Log(Debug::Error) << "Error: trying to add a work item that is already completed";
            return;
        }

        push(std::move(item));
    }

    void WorkQueue::addWorkItemAfter(
        std::shared_ptr<WorkItem> item, std::span<const std::shared_ptr<WorkItem>> dependencies)
    {
        if (item->isDone())
        {
            Log(Debug::Error) << "Error: trying to add a work item that is already completed";
            return;
        }

        if (item->getOnStop() == WorkItemOnStop::Run)
            for (const std::shared_ptr<WorkItem>& dependency : dependencies)
                if (dependency->getOnStop() != WorkItemOnStop::Run)
                    throw std::invalid_argument("A work item to run on stop can't depend on one to drop");

        if (dependencies.empty())
        {
            push(std::move(item));
            return;
        }

        item->mQueue = this;
        // One more than the dependencies, so the item is not pushed before it is added to all of them
        item->mRemainingDependencies = dependencies.size() + 1;
        for (const std::shared_ptr<WorkItem>& dependency : dependencies)
            if (!dependency->addDependent(item))
                --item->mRemainingDependencies;
        if (--item->mRemainingDependencies == 0)
            push(std::move(item));
    }

    void WorkQueue::push(std::shared_ptr<WorkItem> item)
    {
        std::unique_lock<std::mutex> lock(mMutex);
        if (item->getPriority() == WorkItemPriority::High)
            mHighPriorityItems.push_back(std::move(item));
        else
            mNormalPriorityItems.push_back(std::move(item));
        mCondition.notify_one();
    }

    std::shared_ptr<WorkItem> WorkQueue::removeWorkItem()
    {
        std::unique_lock<std::mutex> lock(mMutex);
        while (mHighPriorityItems.empty() && mNormalPriorityItems.empty() && !mIsReleased)
        {
            mCondition.wait(lock);
        }
        std::deque<std::shared_ptr<WorkItem>>& items
            = mHighPriorityItems.empty() ? mNormalPriorityItems : mHighPriorityItems;
        if (items.empty())
            return nullptr;
        std::shared_ptr<WorkItem> item = std::move(items.front());
        items.pop_front();
        return item;
    }

    size_t WorkQueue::getNumItems() const
    {
        std::unique_lock<std::mutex> lock(mMutex);
        return mHighPriorityItems.size() + mNormalPriorityItems.size();
    }

    size_t WorkQueue::getNumActiveThreads() const
    {
        return std::accumulate(
            mThreads.begin(), mThreads.end(), 0u, [](auto r, const auto& t) { return r + t->isActive(); });
    }

    WorkThread::WorkThread(WorkQueue& workQueue)
        : mWorkQueue(&workQueue)
        , mActive(false)
        , mThread([this] { run(); })
    {
    }

    WorkThread::~WorkThread()
    {
        mThread.join();
    }

    void WorkThread::run()
    {
        while (true)
        {
            std::shared_ptr<WorkItem> item = mWorkQueue->removeWorkItem();
            if (!item)
                return;
            mActive = true;
            item->doWork();
            item->signalDone();
            mActive = false;
        }
    }

    bool WorkThread::isActive() const
    {
        return mActive;
    }

}
