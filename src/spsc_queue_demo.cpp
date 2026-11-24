#include "spsc_queue.hpp"

#include <atomic>
#include <iostream>
#include <thread>

int main(){
    constexpr int TOTAL = 1000000;

    SpscQueue<int, 1024> queue;

    std::atomic<bool> done{false};

    std::size_t consumed = 0;
    std::size_t errors = 0;

    std::thread producer([&](){
        for(int i = 1; i <= TOTAL; ++i){
            while(!queue.push(i)) std::this_thread::yield();
        }

        done.store(true, std::memory_order_release);
    }
    );

    std::thread consumer([&](){
        int value;

        while(true){
            if(queue.pop(value)){
                if(value != static_cast<int>(consumed + 1)) ++errors;

                ++consumed;
            }else if(done.load(std::memory_order_acquire)) break;
            else std::this_thread::yield();
        }
    }
    );

    producer.join();
    consumer.join();

    // 输出结果
    std::cout << "Produced: " << TOTAL << '\n';
    std::cout << "Consumed: " << consumed << '\n';
    std::cout << "Errors: " << errors << '\n';

    std::cout << (consumed == TOTAL && errors == 0
                  ? "Test PASSED"
                  : "Test FAILED") << '\n';

    return 0;



}