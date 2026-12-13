// Best-effort process diagnostics used by optional search memory guards.
#pragma once

#include <cstddef>
#include <fstream>
#include <iostream>
#include <string>

#if defined(__linux__)
#include <malloc.h>
#include <unistd.h>
#endif

inline void log_malloc_stats(const std::string& tag) {
#if defined(__linux__)
    const struct mallinfo2 info = mallinfo2();
    std::cerr << "MALLOC_STATS tag=" << tag
              << " arena=" << info.arena
              << " ordblks=" << info.ordblks
              << " hblkhd=" << info.hblkhd
              << " uordblks=" << info.uordblks
              << " fordblks=" << info.fordblks
              << " keepcost=" << info.keepcost << std::endl;
#else
    (void)tag;
#endif
}

inline void trim_process_heap() {
#if defined(__linux__)
    malloc_trim(0);
#endif
}

inline size_t process_resident_kb() {
#if defined(__linux__)
    std::ifstream statm("/proc/self/statm");
    size_t total_pages = 0, resident_pages = 0;
    if (statm >> total_pages >> resident_pages) {
        const long page_size = sysconf(_SC_PAGESIZE);
        if (page_size > 0)
            return resident_pages * static_cast<size_t>(page_size) / 1024;
    }
#endif
    return 0;
}
