// Readback extent only: which rows of an atlas page were rendered this tick.
// Never changes what is rendered or what a sensor receives.
#pragma once
#include <algorithm>
#include <cstdint>

class SwarmDeckPageRows {
public:
   // A tile due this tick occupies rows [y, y + height) of its page.
   void Include(std::uint32_t y, std::uint32_t height) {
      m_first = m_end == 0 ? y : std::min(m_first, y);
      m_end = std::max(m_end, y + height);
   }
   bool Any() const { return m_end > 0; }
   std::uint32_t First() const { return m_first; }
   std::uint32_t Count() const { return m_end - m_first; }
   // Filament's readPixels() uses bottom-left yoffset while atlas tiles are
   // packed top-down; convert [First(), First() + Count()) to bottom-left.
   std::uint32_t ReadPixelsY(std::uint32_t page_height) const {
      return page_height - m_end;
   }

private:
   std::uint32_t m_first = 0;
   std::uint32_t m_end = 0;
};
