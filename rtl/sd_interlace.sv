//
// sd_interlace.sv
//
// Interlaced video through the scandoubler.
//
// The scandoubler takes VSync at the start of an input line, so the half line
// between the two fields is lost: the doubled fields come out 2N and 2N+2
// lines long by turns.
//
// Holding VSync back by one output line in the field whose VSync starts with
// the line makes every field 2N+1 lines long (525 for NTSC, the 640x480
// timing). The other field is then drawn one row lower, which is where its
// lines belong.
//
// This source file is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published
// by the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This source file is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.
//

module sd_interlace
(
	input  clk,

	input  enable,  // interlaced video is being doubled
	input  delay,   // hold VSync back by one output line in this field

	// from the scandoubler, positive pulses; VSync changes at the end of HSync
	input  hs,
	input  vs_in,

	output vs_out
);

reg hs_d, vs_s, vs_l, vs_r;
always @(posedge clk) begin
	hs_d <= hs;
	vs_r <= vs_in;

	if(~hs_d & hs) vs_s <= vs_in; // start of HSync: VSync as the scandoubler left it a line ago
	if(hs_d & ~hs) vs_l <= vs_s;  // end of HSync: exactly one line after vs_r
end

assign vs_out = ~enable ? vs_in : delay ? vs_l : vs_r;

endmodule
