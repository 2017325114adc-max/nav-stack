#include <iostream>

int main(){
    int* data = new int[100];

    data[0] = 100;

    std::cout << data[0] << '\n';

    delete[] data;

    return 0;
}