#pragma once

#include "../../../arnis_adapter.h"

#include <optional>

namespace arnis::statues
{

enum class Form
{
	Statue,
	Bust,
	Sculpture
};

// Rust's statues::form filters indoor, elevated and building-mounted artwork before
// the shared historic renderer places it.
std::optional<Form> form(const tags_t &tags);
std::optional<double> height(const tags_t &tags);
void column(WorldEditor &editor, const ProcessedNode &node, double height, bool figure);
void place(WorldEditor &editor, const ProcessedNode &node, Form form);
void place_on_way(WorldEditor &editor, const ProcessedWay &way, Form form);

} // namespace arnis::statues
