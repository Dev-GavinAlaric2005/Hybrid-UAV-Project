# from io import BytesIO
# import pandas as pd
# from nltk.translate.lepor import alignment
# from prometheus_client.metrics_core import SummaryMetricFamily
# from reportlab.lib.pagesizes import A4, landscape
# from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle
# from reportlab.lib import colors
# from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
# from reportlab.lib.enums import TA_RIGHT
# from reportlab.pdfbase import pdfmetrics
# from reportlab.pdfbase.ttfonts import TTFont
# from pathlib import Path
#
#
# def build_excel(summary, datasets):
#     output = BytesIO()
#     with pd.ExcelWriter(output, engine="openpyxl") as writer:
#         summary.to_excel(writer, sheet_name="Summary", index=False)
#         for name, df in datasets.items():
#             sheet = ("Data_" + name.replace(" ", "_"))[:31]
#             df.to_excel(writer, sheet_name=sheet, index=False)
#     return output.getvalue()
#
#
# def build_pdf(summary, chosen, params):
#     output = BytesIO()
#     doc = SimpleDocTemplate(output, pagesize=landscape(A4), rightMargin=10, leftMargin=28, topMargin=28,
#                             bottomMargin=28)
#     styles = getSampleStyleSheet()
#     title = ParagraphStyle("TitleRTL", parent=styles["Title"], alignment=TA_RIGHT, textColor=colors.HexColor('#15324b'))
#     body = ParagraphStyle("BodyRTL", parent=styles["BodyText"], alignment=TA_RIGHT, leading=15)
#     story = [Paragraph("Hybrid UAV Energy Management - Simulation Report", title), Spacer(1, 12),
#              Paragraph(
#                  "Educational system-level model. Values depend on the entered assumptions and are not validated aircraft performance claims.",
#                  body), Spacer(1, 12)]
#     data = [list(summary.columns)] + summary.round(5).astype(str).values.tolist()
#     table = Table(data, repeatRows=1)
#     table.setStyle(TableStyle([
#         ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor('#15324b')),
#         ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
#         ("GRID", (0, 0), (-1, -1), .4, colors.HexColor('#b8c7d6')),
#         ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, colors.HexColor('#edf3f8')]),
#         ("FONTSIZE", (0, 0), (-1, -1), 8), ("ALIGN", (0, 0), (-1, -1), "CENTER"),
#         ("TOPPADDING", (0, 0), (-1, -1), 6), ("BOTTOMPADDING", (0, 0), (-1, -1), 6)
#     ]))
#     story += [table, Spacer(1, 14), Paragraph("Selected controller time-series sample", styles["Heading2"])]
#     sample = chosen.data.iloc[::max(1, len(chosen.data) // 15)].head(16).round(4)
#     tdata = [list(sample.columns)] + sample.astype(str).values.tolist()
#     t = Table(tdata, repeatRows=1)
#     t.setStyle(TableStyle([
#         ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor('#246b78')),
#         ("TEXTCOLOR", (0, 0), (-1, 0), colors.white),
#         ("GRID", (0, 0), (-1, -1), .3, colors.gray),
#         ("FONTSIZE", (0, 0), (-1, -1), 7)
#     ]))
#     story.append(t)
#     doc.build(story)
#     return output.getvalue()

from io import BytesIO
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.styles import getSampleStyleSheet
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle

def make_pdf_report(summary_df):
    buff=BytesIO()
    doc=SimpleDocTemplate(buff,pagesize=landscape(A4),rightMargin=28,leftMargin=28,topMargin=28,bottomMargin=28)
    styles=getSampleStyleSheet()
    story=[Paragraph("Hybrid UAV Energy Management - Simulation Report",styles["Title"]),
           Spacer(1,12),
           Paragraph("Comparative results for Rule-based, Dynamic Programming (DP), and Model Predictive Control (MPC).",styles["BodyText"]),
           Spacer(1,12)]
    data=[["روش"]+list(summary_df.columns)]
    for idx,row in summary_df.iterrows():
        data.append([str(idx)]+[f"{v:.4f}" for v in row.values])
    table=Table(data,repeatRows=1)
    table.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,0),colors.HexColor("#dbeafe")),
                               ("GRID",(0,0),(-1,-1),0.5,colors.grey),
                               ("FONTNAME",(0,0),(-1,-1),"Helvetica"),
                               ("FONTSIZE",(0,0),(-1,-1),8),
                               ("VALIGN",(0,0),(-1,-1),"MIDDLE"),
                               ("ROWBACKGROUNDS",(0,1),(-1,-1),[colors.white,colors.HexColor("#f3f4f6")])]))
    story.append(table)
    story += [Spacer(1,18),Paragraph("Model note: simplified engineering model; results are simulation outputs, not flight-test certification.",styles["Italic"])]
    doc.build(story)
    return buff.getvalue()
