#include <benchmark/benchmark.h>

#include <components/sceneutil/workqueue.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <semaphore>
#include <utility>
#include <vector>

namespace
{
    using namespace SceneUtil;

    // Keeps the work thread busy, so the added items stay in the queue until it is released
    class BlockingWorkItem final : public WorkItem
    {
    public:
        BlockingWorkItem()
            : WorkItem(WorkItemPriority::High)
        {
        }

        void doWork() override
        {
            mStarted.release();
            mReleased.acquire();
        }

        void waitTillStarted() { mStarted.acquire(); }

        void release() { mReleased.release(); }

    private:
        std::binary_semaphore mStarted{ 0 };
        std::binary_semaphore mReleased{ 0 };
    };

    std::shared_ptr<BlockingWorkItem> blockWorkThread(WorkQueue& queue)
    {
        auto blocking = std::make_shared<BlockingWorkItem>();
        queue.addWorkItem(blocking);
        blocking->waitTillStarted();
        return blocking;
    }

    WorkItemPriority getPriority(std::size_t index, bool mixPriorities)
    {
        return mixPriorities && index % 2 == 1 ? WorkItemPriority::High : WorkItemPriority::Normal;
    }

    // The items are added while the work thread is busy, then it runs them all
    void addThenRun(benchmark::State& state, bool mixPriorities)
    {
        const std::size_t count = static_cast<std::size_t>(state.range(0));
        WorkQueue queue(1);
        std::vector<std::shared_ptr<WorkItem>> items(count);

        for (auto _ : state)
        {
            const std::shared_ptr<BlockingWorkItem> blocking = blockWorkThread(queue);
            for (std::size_t i = 0; i < count; ++i)
            {
                items[i] = std::make_shared<WorkItem>(getPriority(i, mixPriorities));
                queue.addWorkItem(items[i]);
            }
            blocking->release();
            for (const std::shared_ptr<WorkItem>& item : items)
                item->waitTillDone();
        }

        state.SetItemsProcessed(state.iterations() * state.range(0));
    }

    void addThenRunNormal(benchmark::State& state)
    {
        addThenRun(state, false);
    }

    void addThenRunMixed(benchmark::State& state)
    {
        addThenRun(state, true);
    }

    // Every item goes through the queue holding a constant number of the other items, like when the work threads keep
    // up with the added items. The work thread is busy, so the benchmark takes the items itself, and an item that is
    // taken without running can be added again.
    void addRemoveWithQueued(benchmark::State& state)
    {
        WorkQueue queue(1);
        const std::shared_ptr<BlockingWorkItem> blocking = blockWorkThread(queue);
        for (std::int64_t i = 0; i < state.range(0); ++i)
            queue.addWorkItem(std::make_shared<WorkItem>());
        std::shared_ptr<WorkItem> item = std::make_shared<WorkItem>();

        for (auto _ : state)
        {
            queue.addWorkItem(std::move(item));
            item = queue.removeWorkItem();
            benchmark::DoNotOptimize(item);
        }

        blocking->release();
        state.SetItemsProcessed(state.iterations());
    }
}

BENCHMARK(addThenRunNormal)->RangeMultiplier(16)->Range(1, 64 * 1024);
BENCHMARK(addThenRunMixed)->RangeMultiplier(16)->Range(1, 64 * 1024);
BENCHMARK(addRemoveWithQueued)->Arg(0)->RangeMultiplier(16)->Range(1, 64 * 1024);

BENCHMARK_MAIN();
