#pragma once
#include <string>
#include <interfaces/IMavlinkConnection.hpp>

class ConnectionManager {
    public:
        static bool setupConnection(IMavlinkConnection& conn, const std::string& port);
};

    
