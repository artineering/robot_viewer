/**
 * Editor colour themes, written with CodeMirror's own packages.
 *
 * robot.core: replaces the @uiw/codemirror-theme-* packages, which some
 * company npm mirrors don't carry, with two small themes in the same spirit
 * (VS Code Dark+ for the dark page theme, GitHub Light for the light one).
 */
import { EditorView } from '@codemirror/view';
import { HighlightStyle, syntaxHighlighting } from '@codemirror/language';
import { tags as t } from '@lezer/highlight';

function makeTheme({ dark, background, foreground, caret, selection, lineHighlight, gutterForeground, styles }) {
    return [
        EditorView.theme({
            '&': { color: foreground, backgroundColor: background },
            '.cm-content': { caretColor: caret },
            '.cm-cursor, .cm-dropCursor': { borderLeftColor: caret },
            '&.cm-focused .cm-selectionBackground, .cm-selectionBackground, .cm-content ::selection': {
                backgroundColor: selection
            },
            '.cm-activeLine': { backgroundColor: lineHighlight },
            '.cm-gutters': { color: gutterForeground },
            '.cm-activeLineGutter': { color: foreground }
        }, { dark }),
        syntaxHighlighting(HighlightStyle.define(styles))
    ];
}

export const vscodeDark = makeTheme({
    dark: true,
    background: '#1e1e1e',
    foreground: '#d4d4d4',
    caret: '#aeafad',
    selection: '#264f78',
    lineHighlight: 'rgba(255, 255, 255, 0.04)',
    gutterForeground: '#858585',
    styles: [
        { tag: [t.tagName, t.angleBracket], color: '#569cd6' },
        { tag: t.attributeName, color: '#9cdcfe' },
        { tag: [t.attributeValue, t.string], color: '#ce9178' },
        { tag: [t.comment, t.blockComment, t.lineComment], color: '#6a9955', fontStyle: 'italic' },
        { tag: [t.processingInstruction, t.meta, t.documentMeta], color: '#c586c0' },
        { tag: [t.number, t.bool, t.null], color: '#b5cea8' },
        { tag: t.keyword, color: '#569cd6' },
        { tag: t.invalid, color: '#f44747' },
        { tag: t.character, color: '#d7ba7d' }
    ]
});

export const githubLight = makeTheme({
    dark: false,
    background: '#ffffff',
    foreground: '#24292e',
    caret: '#044289',
    selection: '#c8e1ff',
    lineHighlight: 'rgba(0, 0, 0, 0.04)',
    gutterForeground: '#6e7781',
    styles: [
        { tag: [t.tagName, t.angleBracket], color: '#22863a' },
        { tag: t.attributeName, color: '#6f42c1' },
        { tag: [t.attributeValue, t.string], color: '#032f62' },
        { tag: [t.comment, t.blockComment, t.lineComment], color: '#6a737d', fontStyle: 'italic' },
        { tag: [t.processingInstruction, t.meta, t.documentMeta], color: '#d73a49' },
        { tag: [t.number, t.bool, t.null], color: '#005cc5' },
        { tag: t.keyword, color: '#d73a49' },
        { tag: t.invalid, color: '#cb2431' },
        { tag: t.character, color: '#e36209' }
    ]
});
