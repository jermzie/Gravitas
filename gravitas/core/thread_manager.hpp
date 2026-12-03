#pragma once

#include <algorithm>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <type_traits>
#include <vector>

/*
singular main thread (producer)
multiple worker threads (consumer)

within PhysicsEngine::step():
- integrate
- broadphase
- narrowphase
- constraint islands (independent systems)
*/

class ThreadManager {
public:
  // tracks completion of a group of jobs - wait on it with
  // ThreadManager::wait()
  class WorkStatus {
  private:
    friend class ThreadManager;

    size_t jobs_pending = 0; // protected by mutex
    std::condition_variable done_cv;
    std::mutex mutex;
  };

  ThreadManager(size_t num_workers) { init(num_workers); }
  ~ThreadManager() { terminate(); }
  ThreadManager() = default;
  ThreadManager(const ThreadManager &) = delete;
  ThreadManager &operator=(const ThreadManager &) = delete;

  // worker count - together with calling thread - fills every core
  static size_t default_thread_count() {
    unsigned hw = std::thread::hardware_concurrency();
    return hw > 1 ? hw - 1 : 0;
  }

  // workers + the calling thread, which runs jobs inside wait()
  size_t thread_count() const { return workers.size() + 1; }

  // 0 workers is valid - every job then runs serially on the caller in wait()
  void init(size_t num_workers = default_thread_count()) {
    {
      std::lock_guard<std::mutex> lock(work_mutex);
      if (running) {
        return;
      }

      running = true;
    }

    workers.reserve(num_workers);
    for (size_t i = 0; i < num_workers; i++) {
      workers.emplace_back([this] { worker_fn(); });
    }
  }

  void terminate() {
    {
      std::lock_guard<std::mutex> lock(work_mutex);
      if (!running) {
        return;
      }

      running = false;
    }
    work_cv.notify_all();
    for (std::thread &t : workers) {
      if (t.joinable()) {
        t.join();
      }
    }
    workers.clear();
  }

  // caller responsible for status lifetime
  // fn must be copyable (std::function)
  template <typename F> void submit(F &&fn, WorkStatus *status) {
    // count before the job is visible, so a worker never decrements first
    {
      std::lock_guard<std::mutex> lock(status->mutex);
      status->jobs_pending++;
    }
    {
      std::lock_guard<std::mutex> lock(work_mutex);
      work_queue.push_back({std::forward<F>(fn), status});
    }
    work_cv.notify_one();
  }

  // caller responsible for status lifetime
  // runs fn(i) for i in [0, count), split into chunks
  template <typename F>
  void submit_batch(size_t count, F &&fn, WorkStatus *status) {
    if (count == 0) {
      return;
    }

    // divide jobs into chunks - ~4 chunks per thread
    const size_t chunk_size = std::max<size_t>(1, count / (4 * thread_count()));
    const size_t num_chunks = (count + chunk_size - 1) / chunk_size;
    auto shared = std::make_shared<std::decay_t<F>>(std::forward<F>(fn));

    // each chunk counts as one job
    {
      std::lock_guard<std::mutex> lock(status->mutex);
      status->jobs_pending += num_chunks;
    }
    {
      std::lock_guard<std::mutex> lock(work_mutex);

      for (size_t begin = 0; begin < count; begin += chunk_size) {
        const size_t end = std::min(begin + chunk_size, count);

        work_queue.push_back({[shared, begin, end] {
                                for (size_t i = begin; i < end; ++i) {
                                  (*shared)(i);
                                }
                              },
                              status});
      }
    }
    work_cv.notify_all();
  }

  template <typename F> void submit_batch_blocking(size_t count, F &&fn) {
    WorkStatus status;
    submit_batch(count, std::forward<F>(fn), &status);
    wait(status);
  }

  // blocks until all jobs tracked by status finish. the caller runs queued jobs
  // meanwhile, so it is the "+1" in thread_count() and nested submit/wait from
  // inside a job cannot deadlock.
  // only the thread that submits to status may wait on it.
  void wait(WorkStatus &status) {
    while (true) {
      {
        std::lock_guard<std::mutex> lock(status.mutex);
        if (status.jobs_pending == 0) {
          return;
        }
      }

      // help: non-blocking pop (LIFO)
      Work job;
      bool popped = false;
      {
        std::lock_guard<std::mutex> lock(work_mutex);
        if (!work_queue.empty()) {
          job = std::move(work_queue.back());
          work_queue.pop_back();
          popped = true;
        }
      }

      if (popped) {
        run(job);
        continue;
      }

      // queue empty - remaining jobs of status already running on other threads
      std::unique_lock<std::mutex> lock(status.mutex);
      status.done_cv.wait(lock, [&] { return status.jobs_pending == 0; });
      return;
    }
  }

private:
  struct Work {
    std::function<void()> fn;
    WorkStatus *status;
  };

  // execute job, then mark it done. job.status must not be touched afterwards -
  // the waiter may destroy it as soon as the lock is released
  static void run(Work &job) {
    job.fn();

    std::lock_guard<std::mutex> lock(job.status->mutex);
    if (--job.status->jobs_pending == 0) {
      job.status->done_cv.notify_all();
    }
  }

  void worker_fn() {
    while (true) {
      Work job;
      {
        std::unique_lock<std::mutex> lock(work_mutex);

        // sleep until job available or shutdown triggered
        work_cv.wait(lock, [&]() { return !running || !work_queue.empty(); });

        // empty here only when shutting down - drain the queue before exiting
        if (work_queue.empty()) {
          return;
        }

        job = std::move(work_queue.back());
        work_queue.pop_back();
      }
      // execute job outside lock so other workers can acquire
      run(job);
    }
  }

  std::vector<Work> work_queue;    // LIFO
  std::mutex work_mutex;           // protects queue and running
  std::condition_variable work_cv; // notify workers when new work available

  std::vector<std::thread> workers;
  bool running = false;
};
