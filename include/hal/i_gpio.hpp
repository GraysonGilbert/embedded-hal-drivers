#pragma once

namespace hal {

class IGpio {
public:
    virtual ~IGpio() = default;

    virtual void write(bool high) = 0;
    virtual bool read() const = 0;
    virtual void toggle() = 0;
};

}  // namespace hal