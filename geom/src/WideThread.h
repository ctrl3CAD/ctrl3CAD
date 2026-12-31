#pragma once

// A thread with room for the modelling kernel. Cuts and hidden lines of a large assembly go deep, and a
// thread of macOS has a stack of 512 kB only, where the main one has 8 MB: it ends with a bus error.

#include <functional>
#include <memory>
#include <system_error>
#include <thread>
#include <utility>

#ifndef _WIN32
#include <pthread.h>
#endif

namespace ctrl3d::geom {

class WideThread {
public:
    explicit WideThread(std::function<void()> work) {
#ifdef _WIN32
        m_thread = std::thread(std::move(work));
#else
        auto held = std::make_unique<std::function<void()>>(std::move(work));
        pthread_attr_t attributes;
        pthread_attr_init(&attributes);
        pthread_attr_setstacksize(&attributes, std::size_t{16} << 20);
        const int failed = pthread_create(&m_thread, &attributes, [](void* given) -> void* {
            const std::unique_ptr<std::function<void()>> mine(static_cast<std::function<void()>*>(given));
            (*mine)();
            return nullptr;
        }, held.get());
        pthread_attr_destroy(&attributes);
        if (failed != 0) throw std::system_error(failed, std::generic_category());
        held.release();
#endif
    }
    WideThread(const WideThread&) = delete;
    WideThread& operator=(const WideThread&) = delete;
    // Has to be called once.
    void join() {
#ifdef _WIN32
        m_thread.join();
#else
        pthread_join(m_thread, nullptr);
#endif
    }

private:
#ifdef _WIN32
    std::thread m_thread;
#else
    pthread_t m_thread{};
#endif
};

}  // namespace ctrl3d::geom
