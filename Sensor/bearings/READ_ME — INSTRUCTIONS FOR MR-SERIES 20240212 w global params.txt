


INSTRUCTIONS


This library is somewhat equivalent to my earlier upload of the miniature deep groove MR bearing series, except that I incorporated the more commercial approach of incorporating a separate, linked global parameters (equations) file to globally (in one place) control the corner radii, font size, indicia extrusion height, seal face inset, seal panel span, and side chamfers for the entire library at once. Unfortunately, SolidWorks forces you to manually apply the calculated font sizes and to manually rebuild each bearing file after revising these parameters in the "p  BEARING, MR-SERIES 20240212 — GLOBAL PARAMS.txt" file, but it is still far more efficient to do so in one consolidated place than in every separate bearing file.

It is further possible that this library may not be as portable as the previous upload, because the global parameters file must at least be saved to the same directory as the related bearing files; and thus, potentially stored path information may undermine usage unless the linked parameters are first deleted from the bearing files and then re-imported as originally linked from "p  BEARING, MR-SERIES 20240212 — GLOBAL PARAMS.txt."

The principal reason for this revision of the earlier upload was to accommodate the larger seal labels of this release. A further difference from the first release is that the labels have been boss-extruded (as opposed to cut-extruded), which of course is in keeping with actual practice.

With these refinements then, this COMPLETE MR Series, Miniature Deep Groove Lever Bearing Library contains the following bearings in both SLDPRT and STEP formats:

MR31-2RS (1x3x1.5mm)
MR41-2RS (1.2x4x1.8mm)
MR52-2RS (2x5x2mm)
MR62-2RS (2x6x2.5mm)
MR63-2RS (3x6x2mm)
MR72-2RS (2x7x2.5mm)
MR74-2RS (4x7x2mm)
MR82-2RS (2.5x8x2.5mm)
MR83-2RS (3x8x2.5mm)
MR84-2RS (4x8x2mm)
MR85-2RS (5x8x2mm)
MR93-2RS (3x9x2.5mm)
MR95-2RS (5x9x2.5mm)
MR104-2RS (4x10x3mm)
MR105-2RS (5x10x3mm)
MR106-2RS (6x10x2.5mm)
MR117-2RS (7x11x2.5mm)
MR126-2RS (6x12x3mm)
MR128-2RS (8x12x2.5mm)
MR137-2RS (7x13x3mm)
MR148-2RS (8x14x3.5mm)



The models are usefully simplified, parameterized representations, which allow you to create any like bearing type in seconds, by little more than modifying three equation values:

_i__BORE
_i__OUTSIDE_DIAMETER
_i__WIDTH



Thus to create a further bearing model from any of the SLDPRT files, you may:

1. 	Save a copy of SLDPRT source file to an appropriate model name;

2.	open that file; right-click "Equations" in your feature manager; and select "Manage equations" from the responding popup;

3.	assign your further model's required values to the _i__BORE, _i__OUTSIDE_DIAMETER, and _i__WIDTH fields (the "_i__" prefix is meant to indicate input).

4.	OK-close your equations interface, save your file; and you have your new bearing.



To apply appropriate indicia to a new bearing model, first note the value of the equation parameter "__user_applied_FONT_SIZE," which (because this series of bearings is so small) calculates the reasonable maximum font size for labeling a bearing prescribed by your input values. Because of weak parametization support, you will have to manually assign this font-size value in the following steps:

5.	Expand the bottom INDICIA folder in your file's feature manager;

6.	expand the "Boss-Extrude SEAL LABEL 1" feature within that folder and open its sketch, "Sketch TEXT RADIUS 1";

7.	double-click the text in that sketch to open the text feature in your feature manager;

8.	input the desired text indicia into the text field;

6.	click the Font button below, and assign the value of __user_applied_FONT_SIZE to your text height field (which must remain toggled to "units");

7.	OK-close the font dialog and sketch, and apply the same steps 5-7 to Sketch TEXT RADIUS 2 of Boss-Extrude SEAL LABEL 2, and you have your new bearing.

Obviously, to manually apply a re-calculated font size, you would simply omit step 8.



Obvious further relationships in the remaining formulae make it possible to further customize these files to generate such representations of further bearing formats. While the units of the supplied prototyping file (p  BEARING, m_MODEL, TYPE_____proto.SLDPRT) are set to millimeters, you may further set the units otherwise to generate other model designations or families of bearings in any further units.



NOTES

In order to eliminate the redundant overhead of redundantly representing bearing internals (as may be especially costly in large assemblies), only exterior surfaces are represented in these models. Note further that aside from the bore, OD, and width parameters, the further features generated comply only to the general range of possible manufactured products, in all of which other respects the manufacturers too are granted leeway. In other words, the models conform to the ISO standard in its own mere fundamental terms of bore, outside diameter, width, and maximum "chamfer" (corner radii or fillet) dimensions.

Should you have the abnormal need to deviate from the typical ISO format, the remainder of equation parameters may easily be revised or amended to generate whatever geometrically like bearing you may require.









